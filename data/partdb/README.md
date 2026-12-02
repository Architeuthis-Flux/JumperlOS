# The part library

These files are the parts the Jumperless knows about, the ones in `Parts` > `Place Part`, the ones `Auto Scan` can name, and what `partdb_find()` and `partdb_list()` return in MicroPython. `scripts/generate_partdb.py` turns them into `src/partdb/PartDbData.h`, which gets compiled into the firmware. The format is written up at the top of that script.

## Adding a part

**1. Make the record.** For a chip, plug it into a V5 and run `part_characterize.py` (it's in `/python_scripts/examples/` on the board, and `scripts/ex/` here). You fill in the pin names from the datasheet and which pins are inputs and outputs, it reads the chip's protection diodes, powers it, steps the inputs and writes what the outputs did to `/partdb/<ID>.yaml`. For anything that isn't a chip (a module, a display, a transistor) there's nothing to measure, write the record by hand, it's just `id`, `desc`, `package`, `pins`, and `i2c` if it has an address.

**2. Check it.**

```
python3 scripts/generate_partdb.py --check 7486.yaml
```

That runs the same parser and the same rules as the built in files, and builds the tables with your record added, so it'll tell you if the id or an alias is already taken. It doesn't write anything.

**3. Send it.** Any of these works:

- A pull request. Paste the record into the family file it belongs in (`logic_7400.yaml`, `analog.yaml`, ...), leave out the `class:` / `subclass:` lines if they match the file's, run `python3 scripts/generate_partdb.py`, and commit the `.yaml` and `src/partdb/PartDbData.h` together.
- The JumperNet registry (not live yet, it needs the registry worker and JumperIDE with the parts shelf deployed). Open the `.yaml` in [JumperIDE](https://ide.jumperless.org) and the upload row in the registry list says `Upload part to registry`. It lands in `cloudflare/script-registry-worker/parts/` in the [JumperIDE repo](https://github.com/Architeuthis-Flux/JumperIDE) and gets copied in here from there.
- An issue with the file pasted in.

## Merging one

`--check` it, paste it into its family file, give it a `pop:` if it should sort near the top of the picker. The script captures every input combination (64 `vec:` lines for six inputs), which is fine to keep, or trim it down to the steps that tell it apart from its neighbors. The measured supply current is in the comments at the top of the file, an `icc:` band is only worth adding when it's the thing that separates two parts with the same truth table (it needs a fixed `vec_supply`). Then regenerate, build both boards, and run the host check:

```
python3 scripts/generate_partdb.py
python3 test/test_parts_text/parts_text_check.py
```

## Where the pin names come from

The datasheet, typed in by hand. Pin functions are facts, not anyone's copyright, but the tables in Fritzing, KiCad and the AVR component testers are CC-BY-SA or GPL, so nothing gets imported from those. Every file starts with a `# source:` line that says where its facts came from and the generator refuses a file without one.
