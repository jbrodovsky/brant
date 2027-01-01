# Security policy

## Supported versions

The newest release and `main` get fixes.

## Reporting a vulnerability

**Please don't open a public issue for a security vulnerability.**

Report it through GitHub's
[private vulnerability reporting](https://docs.github.com/en/code-security/security-advisories/guidance-on-reporting-and-writing-information-about-vulnerabilities/privately-reporting-a-security-vulnerability):
on the repository's **Security** tab, choose **Report a vulnerability**. Only the maintainers can see the report.

Please include:

- the version or the commit,
- the target, for example `x86_64-unknown-linux-gnu` or `thumbv7em-none-eabihf`,
- the smallest input that shows the problem, and
- what somebody could do with it.

You should get an answer within a week. We'll agree on when to publish it with you, and name you in the advisory unless
you'd rather not be.

## What counts

- **Input from outside that does harm:** bytes on the serial line (`brant-msgs`), a config, mission or map file, or a
  position from another source that makes the code panic, hang or do what it should refuse.
- **The serial line has a checksum, but no signature.** Whoever can write to it can send missions and requests. That is how
  it is designed, so protect the line itself. A way around the checks that the vehicle does make is a vulnerability.
- **A vehicle that flies badly** is a normal bug. Please open an issue for it.

Brant has flown in simulation only. Don't rely on it where somebody could get hurt.
