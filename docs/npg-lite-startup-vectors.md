# NPG Lite v0.1 idle startup examples

These 20-byte frames are for the Lite profile at 500 samples per second per channel.
They use 12-bit samples, encoding 2, no XYZ and a CRC-16 checked over the first 18 bytes.
The final two bytes store the CRC low byte first.

| Idle startup fixture | Active and available masks | Frame |
| --- | --- | --- |
| Three channels | `0x0007` | `4348010001000100f40100000c02070007001b6b` |
| Six channels | `0x003f` | `4348010001000100f40100000c023f003f000d4e` |

Run from the repository root with Python 3:

```sh
python3 tests/test_npg_lite_startup.py -v
```

All five tests should pass. The three rejection cases distinguish a short frame,
a corrupt CRC and an invalid mask with a valid CRC.
