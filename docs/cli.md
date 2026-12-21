# CLI Reference

Run as `python -m drone_mapping <command>` or, after installation,
`drone-mapping <command>`.

| Command | Purpose |
|---|---|
| `demo` | end-to-end synthetic demonstration of every subsystem |
| `plan` | survey plan summary as JSON (`--waypoints`, `--mosaic`) |
| `report` | Markdown survey report (`--output FILE`) |
| `compare` | altitude comparison table (`--altitudes 40,60,80,100`) |
| `gsd` | GSD/footprint calculator (`--target-gsd` inverts it) |
| `cameras` | list camera presets |
| `tiles` | slippy-map tile for a coordinate |
| `export` | plan + export mission (`--format`, `--output`) |
| `telemetry` | analyse a telemetry CSV (`--file`, else synthetic) |
| `routes` | list API-like routes |

Shared planning flags: `--lat --lon --width --height --altitude --camera
--front-overlap --side-overlap --speed --rotation --margin`.

## Examples

```bash
python3 -m drone_mapping plan --lat 30 --lon 31 --width 400 --height 300 --altitude 80
python3 -m drone_mapping compare --altitudes 40,60,80,100,120
python3 -m drone_mapping export --format kml --output survey.kml
python3 -m drone_mapping gsd --target-gsd 2.0
python3 -m drone_mapping telemetry --file flight.csv
```
