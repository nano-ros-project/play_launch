//! Each case this crate builds, written as one `rta-check` line by
//! ros-contract's certificate crate (`ros-launch-manifest-cert`, #31).
//!
//! The cases are the crate's own types ([`crate::certificate`] re-exports
//! them); [`crate::certificate`] maps an executor to one, which is
//! play_launch's part. The crate's strict [`Line::to_line`] refuses a key
//! the format does not define or a required one left out, so no line
//! reaches `rta-check` that its decoder would refuse.

use crate::certificate::{BelowCase, Case, ClusterCase, PoolCase, SystemCase};
use ros_launch_manifest_cert::Line;

/// A line the certificate crate refused to write, and why: a bug in the
/// mapping, since every case this crate builds is meant to be well formed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Refused {
    pub id: String,
    pub why: String,
}

impl std::fmt::Display for Refused {
    fn fmt(&self, out: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            out,
            "ros-contract's certificate crate refused to write case {}: {}",
            self.id, self.why
        )
    }
}

/// A case this crate builds, written as one `rta-check` line.
pub trait CertLine {
    /// The case's `id`.
    fn id(&self) -> &str;
    /// The case as the certificate crate's line.
    fn cert(&self) -> Line;
    /// The case's line, as the certificate crate writes it.
    fn line(&self) -> Result<String, Refused> {
        self.cert().to_line().map_err(|e| Refused {
            id: self.id().to_string(),
            why: e.to_string(),
        })
    }
}

macro_rules! cert_line {
    ($t:ty, $variant:ident) => {
        impl CertLine for $t {
            fn id(&self) -> &str {
                &self.id
            }
            fn cert(&self) -> Line {
                Line::$variant(self.clone())
            }
        }
    };
}
cert_line!(Case, Core);
cert_line!(SystemCase, System);
cert_line!(ClusterCase, Cluster);
cert_line!(PoolCase, Pool);
cert_line!(BelowCase, Below);

/// The case's line, read back by the certificate crate: `Err` where what it
/// reads is not the case that wrote it (#31). The tests check every line
/// they write with it.
pub fn round_trip(case: &dyn CertLine) -> Result<String, String> {
    let line = case.line().map_err(|e| e.to_string())?;
    let back = Line::parse(&line).map_err(|e| format!("it does not read back ({e}): {line}"))?;
    if back == case.cert() {
        Ok(line)
    } else {
        Err(format!("it reads back as another case: {line}"))
    }
}
