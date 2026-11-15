# Profile tool

`dbctl.py` validates profiles, prepares private factory NVS, builds target-specific
firmware, backs up/checks a device before flashing, and manages firmware through
an independent USB/UART JSON console.

See [commissioning and test-day debugging](../docs/COMMISSIONING.md) for setup,
wiring, secrets, preservation of existing NVS, factory provisioning and staged
acceptance checks.

```sh
python tools/dbctl.py --help
python tools/dbctl.py validate profiles/base-c3-dualuart.json
python -m unittest discover -s test -p test_profile_tool.py -v
```

Do not run firmware builds concurrently: the existing frontend build directory is
shared. All generated factory NVS and full-flash backups contain private data;
keep output under the ignored `build/` directory or a protected location.
