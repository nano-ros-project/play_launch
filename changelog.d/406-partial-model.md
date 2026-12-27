- **Changed:** `resolve`/`dump --missing-packages collect` writes the
  partial model itself when packages are missing (#406): `meta.partial:
  true` and `meta.unresolved_packages` (each package with the file, XML
  line, scope and what was skipped for every reference), at SystemModel
  schema 8, to the output path or stdout, with exit status 1. The
  `<output>.unresolved.yaml` sidecar is gone. A complete run is unchanged,
  byte for byte, at schema 7. `up`, `export --model`, `measure` and
  `contract capture` refuse a partial model through `ensure_complete()`,
  naming each missing package and where it was asked for; `context` reads
  it and says it is partial.
