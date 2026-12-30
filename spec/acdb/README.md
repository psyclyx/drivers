# halos-acdb

Reader for the audio calibration database (ACDB) of phones with
AudioReach. The DSP knows modules. Which of them make up a use case, how
they connect and what their settings are is in this file of the phone,
`vendor/etc/acdbdata/*/acdb_cal.acdb`. The SM8850 is the first user, with
[`halos-audioreach`](../audioreach) and [`halos-q6apm`](../../drivers/sound/q6apm).

`Database` borrows the file and copies nothing. A use case is a vector of
keys and values, as in Qualcomm's tools.

1. `registrations` lists the libraries that the DSP must know before a
   graph uses one of their modules.
2. `graph` finds the use case. `Graph::properties` gives the containers,
   modules and links of each sub-graph, and `connection` what joins two.
3. `calibration` gives the settings of a sub-graph for a volume or a scene.
   Those that `is_persistent` names are for the register command.
4. `tag` gives single settings, such as the pins of an I2S port for a
   number of channels. `tagged` finds the module behind a tag.

Parameters go into `audioreach::remote::Parameters` as they are.

Source: audioreach-graphservices
`acdb/{inc/acdb_file_mgr.h,src/acdb_command.c,src/acdb_data_proc.c}`, the
vendor's user space (BSD-3-Clause-Clear). There is no Linux driver.

| Component | Tier | Evidence |
| --- | --- | --- |
| Every table, damaged files | T1 | 2 tests and 1 property test on a synthetic file |
| A file of a phone | T1 | `ACDB=<path> KEYS=<id>=<value>,.. CAL=.. cargo test -p halos-acdb vendor_file -- --nocapture` prints a use case |

Without the variables the last test does nothing, and no part of a
phone's file is in this repository.

Known gaps: voice calibration (`VC*`), global persistent calibration
(`G*`) and delta files are not read.
