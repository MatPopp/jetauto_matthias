# Results

Written by `scripts/compare_detectors.py`.

| Way | Objects found | Containers found | Cut off ones found | False | Closed box noted | Part or wrong kind | Double | Merged | Position (median) | Time per image (slowest) | GPU memory |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A. Floor fit | 26 of 41 | 12 of 15 | 5 of 15 | 6 | 0 | 4 | 0 | 5 | 0.6 cm | 215 ms (755) | - |
| B. YOLO26s | 7 of 41 | 6 of 15 | 0 of 15 | 0 | 0 | 0 | 0 | 1 | 0.6 cm | 121 ms (161) | 122 MB |
| C. FastSAM-s | 33 of 41 | 14 of 15 | 8 of 15 | 29 | 0 | 3 | 0 | 3 | 0.3 cm | 522 ms (733) | 271 MB |
| C. MobileSAM | 33 of 41 | 13 of 15 | 7 of 15 | 57 | 0 | 1 | 0 | 5 | 0.3 cm | 11395 ms (11780) | 3886 MB |
| D. YOLOE-26s, no words | 39 of 41 | 14 of 15 | 8 of 15 | 0 | 0 | 2 | 0 | 2 | 0.2 cm | 298 ms (539) | 298 MB |
| D. YOLOE-26s, words | 30 of 41 | 13 of 15 | 7 of 15 | 0 | 0 | 0 | 0 | 2 | 0.2 cm | 162 ms (256) | 166 MB |
| A + FastSAM-s | 33 of 41 | 14 of 15 | 9 of 15 | 33 | 0 | 3 | 0 | 3 | 0.3 cm | 615 ms (1531) | 271 MB |
| A + MobileSAM | 33 of 41 | 14 of 15 | 8 of 15 | 61 | 0 | 2 | 0 | 5 | 0.3 cm | 11589 ms (12396) | 3886 MB |
| A + YOLOE-26s, no words | 39 of 41 | 14 of 15 | 8 of 15 | 6 | 0 | 2 | 0 | 2 | 0.2 cm | 421 ms (1125) | 298 MB |
| A + YOLOE-26s, words | 34 of 41 | 14 of 15 | 7 of 15 | 6 | 0 | 1 | 0 | 3 | 0.2 cm | 335 ms (771) | 166 MB |

## By distance

| Way | below 1 m | 1 to 1.5 m | 1.5 to 2 m |
|---|---|---|---|
| A. Floor fit | 25 of 33 | 12 of 22 | 1 of 1 |
| B. YOLO26s | 6 of 33 | 7 of 22 | 0 of 1 |
| C. FastSAM-s | 29 of 33 | 17 of 22 | 1 of 1 |
| C. MobileSAM | 28 of 33 | 17 of 22 | 1 of 1 |
| D. YOLOE-26s, no words | 31 of 33 | 21 of 22 | 1 of 1 |
| D. YOLOE-26s, words | 26 of 33 | 16 of 22 | 1 of 1 |
| A + FastSAM-s | 29 of 33 | 17 of 22 | 1 of 1 |
| A + MobileSAM | 28 of 33 | 18 of 22 | 1 of 1 |
| A + YOLOE-26s, no words | 31 of 33 | 21 of 22 | 1 of 1 |
| A + YOLOE-26s, words | 30 of 33 | 17 of 22 | 1 of 1 |
