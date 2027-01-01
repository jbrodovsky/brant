//! Tables while their rows are read.

use std::collections::HashMap;

use crate::logs::table::Table;

/// Tables that grow row by row.
#[derive(Debug, Default)]
pub(super) struct TableBuilder {
    tables: Vec<Growing>,
    places: HashMap<(String, u8), usize>,
}

/// A table with its columns in the order of the fields.
#[derive(Debug)]
struct Growing {
    name: String,
    instance: u8,
    fields: Vec<String>,
    time_us: Vec<u64>,
    columns: Vec<Vec<f64>>,
}

impl TableBuilder {
    /// The place of the table called `name` of this `instance`, whose rows have these `fields`. A table whose fields
    /// change within a file keeps the first ones.
    pub(super) fn place<'a>(&mut self, name: &str, instance: u8, fields: impl Iterator<Item = &'a str>) -> usize {
        if let Some(place) = self.places.get(&(name.to_owned(), instance)) {
            return *place;
        }
        let place = self.tables.len();
        self.places.insert((name.to_owned(), instance), place);
        let fields: Vec<String> = fields.map(str::to_owned).collect();
        self.tables.push(Growing {
            name: name.to_owned(),
            instance,
            columns: vec![Vec::new(); fields.len()],
            fields,
            time_us: Vec::new(),
        });
        place
    }

    /// Adds a row to the table at `place`. Its `numbers` are in the order of the fields. A row with another number of
    /// them is left out.
    pub(super) fn add(&mut self, place: usize, time_us: u64, numbers: impl ExactSizeIterator<Item = f64>) {
        let Some(table) = self.tables.get_mut(place) else {
            return;
        };
        if numbers.len() != table.columns.len() {
            return;
        }
        table.time_us.push(time_us);
        for (column, number) in table.columns.iter_mut().zip(numbers) {
            column.push(number);
        }
    }

    /// The tables that have a row.
    pub(super) fn finish(self) -> Vec<Table> {
        self.tables
            .into_iter()
            .filter(|table| !table.time_us.is_empty())
            .map(|table| Table {
                name: table.name,
                instance: table.instance,
                time_us: table.time_us,
                columns: table.fields.into_iter().zip(table.columns).collect(),
            })
            .collect()
    }
}
