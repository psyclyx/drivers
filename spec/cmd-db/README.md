# halos-cmd-db

The command database that the always-on processor leaves in reserved
memory, as read by `drivers/soc/qcom/cmd-db.c` (mainline and
`android_kernel_oneplus_sm8850` b41ca28f). `Db` looks up a resource by
name and gives its accelerator address and auxiliary data. `aux` decodes
the two formats clients use: bus clock manager factors and the voltage
corners of a rail. `same_resource` is the rule the RSC uses to keep two
requests to one resource from being in flight together.

Map the `qcom,cmd-db` region write-combining and pass it as any
`hw::ByteSource`. The table does not change after boot. `standalone`
reports a platform without RPMh accelerators, where no request may be
sent.

Unlike Linux, entries whose header or auxiliary data lies outside the
mapping are skipped, and an entry with address zero reads as absent.

| Component | Tier | Evidence |
|---|---|---|
| Lookup, auxiliary data | T1, T3 | two layout tests, two property tests (row scan, arbitrary bytes), a Kani proof that no entry leaves the mapping |
| Addresses, names, corners | T3 | three Kani proofs |

Model-only: no table from the phone has been read.
