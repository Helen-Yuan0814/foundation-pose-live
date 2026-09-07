# YCB 010_potted_meat_can

Downloaded 2026-09-06 from the official YCB Object and Model Set:

- Dataset: https://ycb-benchmarks.s3.amazonaws.com/index.html
- Archive: https://ycb-benchmarks.s3.amazonaws.com/data/google/010_potted_meat_can_google_16k.tgz
- Authors: Berk C. Calli, Arjun Singh, Aaron Walsman, Siddhartha Srinivasa,
  Pieter Abbeel, Aaron M. Dollar.
- Dataset license: Creative Commons Attribution 4.0 International (CC BY 4.0).
  https://creativecommons.org/licenses/by/4.0/

Archive members `010_potted_meat_can/google_16k/{textured.obj,textured.mtl,texture_map.png}`
were extracted. `textured.obj` was renamed `meat_can.obj`; file contents,
coordinates, material names and texture are unchanged. The OBJ references
`textured.mtl`, which references `texture_map.png` in this directory.
No recentering, scaling, mesh repair or orientation change was applied.

SHA-256:

```text
archive         197f0741d40c740e94bccb11dec6be7a4d6473dd3d140f500a0b4357efcab604
meat_can.obj    07c0d2c0dcc12c5e0e7ce7284c438c8077651aeec8ba1938f676aadfddc4f5ff
textured.mtl    a779e1d8a29bdbc18ee724b7faa2e1e53591cbc2ee451ff38c64df7222c3f31e
texture_map.png f5f3957a6ed349a75b7e257dab544188bad4fcb85ecfe09d12cb16e2ec628337
```
