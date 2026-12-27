- **Fixed:** `check` built a contract's span index again for every line
  it reported, so a contract with many findings took seconds:
  `contract_supervised`'s check fell from 9.8 s to 2.8 s in a debug build.
  The index is built once per contract text (#457).
