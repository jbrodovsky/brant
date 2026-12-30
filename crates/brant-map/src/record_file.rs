//! Records of maps as files.
//!
//! A file begins with `BRANTMAP` and the number of its format. Then come the places with their scans, the way and the loops. All
//! numbers are little-endian, and as exact as in memory. So a mapper that goes on with a file does the same, bit for bit, as one that
//! goes on with the record that was saved.

use std::ffi::OsString;
use std::fs;
use std::path::Path;

use strapdown::Micros;
use strapdown::nalgebra::{Matrix3, Vector2};

use crate::graph::Link;
use crate::place::Place;
use crate::record::{Kept, MapRecord, View};
use crate::{MapError, ScanPoints};

const MAGIC: [u8; 8] = *b"BRANTMAP";
/// Goes up when the format changes.
const FORMAT: u32 = 1;

impl MapRecord {
    /// Writes everything to a file. One that is there already is replaced only once the new one is complete.
    ///
    /// A scan with 360 beams needs 6 KB, and there is about one for every 10 cm of the way.
    ///
    /// # Errors
    ///
    /// Returns [`MapError::File`] if the file can't be written, and [`MapError::Unsaved`] if `path` doesn't name one.
    pub fn save(&self, path: impl AsRef<Path>) -> Result<(), MapError> {
        let path = path.as_ref();
        let name = path.file_name().ok_or(MapError::Unsaved("its path names no file"))?;
        let mut unfinished = OsString::from(name);
        unfinished.push(".unfinished");
        let unfinished = path.with_file_name(unfinished);
        let written = fs::write(&unfinished, self.to_bytes()).and_then(|()| fs::rename(&unfinished, path));
        written.map_err(|source| MapError::File {
            path: path.to_owned(),
            source,
        })
    }

    /// Reads a file that was [saved](Self::save).
    ///
    /// # Errors
    ///
    /// Returns [`MapError::File`] if the file can't be read, and [`MapError::Unreadable`] if it isn't such a file, or is broken.
    pub fn load(path: impl AsRef<Path>) -> Result<Self, MapError> {
        let path = path.as_ref();
        let bytes = fs::read(path).map_err(|source| MapError::File {
            path: path.to_owned(),
            source,
        })?;
        Self::from_bytes(&bytes).map_err(|what| MapError::Unreadable {
            path: path.to_owned(),
            what,
        })
    }

    fn to_bytes(&self) -> Vec<u8> {
        let mut file = Written(MAGIC.to_vec());
        file.0.extend(FORMAT.to_le_bytes());
        file.count(self.views.len());
        for (view, place) in self.views.iter().zip(self.graph.places()) {
            file.place(place);
            file.0.extend(view.drive.to_le_bytes());
            file.number(view.way);
            file.count(view.scans.len());
            for scan in &view.scans {
                file.0.extend(scan.points.taken_at().0.to_le_bytes());
                file.place(&scan.seen);
                file.point(scan.points.sensor());
                file.count(scan.points.points().len());
                for point in scan.points.points() {
                    file.point(*point);
                }
            }
        }
        for links in [self.graph.way(), self.graph.loops()] {
            file.count(links.len());
            for link in links {
                file.count(link.from);
                file.count(link.to);
                file.place(&link.moved);
                link.information.iter().for_each(|number| file.number(*number));
            }
        }
        file.0
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self, &'static str> {
        let mut file = Unread(bytes);
        if file.take::<8>() != Ok(MAGIC) {
            return Err("it isn't the record of a map");
        }
        if u32::from_le_bytes(file.take()?) != FORMAT {
            return Err("its format is that of another version");
        }
        let views = file.list(|file| Ok((file.place()?, file.view()?)))?;
        let (places, views) = views.into_iter().unzip();
        let way = file.list(Unread::link)?;
        let loops = file.list(Unread::link)?;
        if !file.0.is_empty() {
            return Err("something comes after its end");
        }
        Self::from_parts(places, way, loops, views)
    }
}

/// The bytes of a file to be.
struct Written(Vec<u8>);

impl Written {
    fn number(&mut self, number: f64) {
        self.0.extend(number.to_le_bytes());
    }

    fn count(&mut self, count: usize) {
        self.0.extend((count as u64).to_le_bytes());
    }

    fn point(&mut self, point: Vector2<f64>) {
        self.number(point.x);
        self.number(point.y);
    }

    fn place(&mut self, place: &Place) {
        self.point(place.position);
        self.number(place.heading);
    }
}

/// What is still to be read of a file.
struct Unread<'a>(&'a [u8]);

impl Unread<'_> {
    fn take<const COUNT: usize>(&mut self) -> Result<[u8; COUNT], &'static str> {
        let (taken, rest) = self.0.split_first_chunk().ok_or("it ends too early")?;
        self.0 = rest;
        Ok(*taken)
    }

    fn number(&mut self) -> Result<f64, &'static str> {
        let number = f64::from_le_bytes(self.take()?);
        number.is_finite().then_some(number).ok_or("a number isn't finite")
    }

    fn count(&mut self) -> Result<usize, &'static str> {
        usize::try_from(u64::from_le_bytes(self.take()?)).map_err(|_| "a count is too large")
    }

    /// Never takes more memory than the file has, however many entries it claims.
    fn list<T>(&mut self, mut one: impl FnMut(&mut Self) -> Result<T, &'static str>) -> Result<Vec<T>, &'static str> {
        (0..self.count()?).map(|_| one(self)).collect()
    }

    fn point(&mut self) -> Result<Vector2<f64>, &'static str> {
        Ok(Vector2::new(self.number()?, self.number()?))
    }

    fn place(&mut self) -> Result<Place, &'static str> {
        Ok(Place {
            position: self.point()?,
            heading: self.number()?,
        })
    }

    fn view(&mut self) -> Result<View, &'static str> {
        let drive = u32::from_le_bytes(self.take()?);
        let way = self.number()?;
        let mut scans = self.list(Self::scan)?.into_iter();
        let first = scans.next().ok_or("a place has no scan")?;
        // The first scan of a view is where the view is from.
        if first.seen != Place::HERE {
            return Err("a scan is at the wrong place");
        }
        let mut view = View::new(drive, way, first.points);
        view.scans.extend(scans);
        Ok(view)
    }

    fn scan(&mut self) -> Result<Kept, &'static str> {
        let taken_at = Micros(u64::from_le_bytes(self.take()?));
        let seen = self.place()?;
        let sensor = self.point()?;
        let points = self.list(Self::point)?;
        Ok(Kept {
            points: ScanPoints::from_parts(taken_at, sensor, points),
            seen,
        })
    }

    fn link(&mut self) -> Result<Link, &'static str> {
        let (from, to) = (self.count()?, self.count()?);
        let moved = self.place()?;
        let mut information = Matrix3::zeros();
        for number in information.iter_mut() {
            *number = self.number()?;
        }
        Ok(Link {
            from,
            to,
            moved,
            information,
        })
    }
}
