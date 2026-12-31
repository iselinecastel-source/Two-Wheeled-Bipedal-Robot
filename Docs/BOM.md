# Bill of materials

20 lines, **433.39 €** before shipping: 411.40 € of electronics and 21.99 € of mechanical parts. The spreadsheet with every column is [BOM.xlsx](BOM.xlsx).

> **The first working prototype has no batteries.** It runs on an external 24 V DC power supply, which is not in this list. The batteries, their connectors and the 12 V regulators below are planned parts and are not used yet.

| ID | Part | Qty used | Specifications | Seller | Price (€) |
|---|---|---|---|---|---|
| 01 | [MPU6050 IMU](https://www.conrad.fr/fr/p/joy-it-mpu6050-capteur-d-acceleration-1-pc-s-convient-pour-kits-de-developpement-bbc-micro-bit-arduino-raspberry-p-2136256.html) | 1 | 6DOF, 16bit | Conrad | 4.99 |
| 02 | [3S LiPo battery](https://www.conrad.fr/fr/p/pack-de-batterie-lipo-11-1-v-2300-mah-tattu-ta-45c-2300-3s1p-45-c-softcase-xt60-1542437.html) *(not used yet)* | 2 | 3S, 2300mAh, 45C | Conrad | 97.98 |
| 03 | [ESP32-S3 DevKitC-1 N8R8](https://www.conrad.fr/fr/p/espressif-esp32-s3-devkitc-1-n8r8-carte-de-developpement-2685021.html) | 1 | BLE, 40MHz, WIFI | Conrad | 19.99 |
| 04 | [XT60 connector](https://www.conrad.fr/fr/p/reely-re-6586515-fiche-male-pour-batterie-xt60-3-5-mm-a-souder-1-pc-s-2195505.html) *(not used yet)* | 2 | 16*8 (LxH) (mm) | Conrad | 3.58 |
| 05 | [Signal cable](https://www.conrad.fr/fr/p/tru-components-tc-9475604-cable-de-signal-7-x-0-2-mm-multicolore-1-set-2368901.html) | 4 m | 24 AWG, 60 (L) (m) total | Conrad | 8.99 |
| 06 | [Perfboard](https://www.conrad.fr/fr/p/platine-d-experimentation-rademacher-wr-typ-907-1-vk-c-907-1-ep-epoxy-l-x-l-80-mm-x-50-mm-35-m-pas-2-54-mm-1-pc-s-527296.html) | 1 | 80 x 50 (LxW) (mm), 19 channel 26 rows | Conrad | 7.58 |
| 07 | [2 pin screw terminal](https://www.conrad.fr/fr/p/bornier-a-vis-te-connectivity-282837-2-1-40-mm-nombre-de-poles-2-vert-1-pc-s-1421684.html) | 2 | 16 AWG MAX | Conrad | 3.65 |
| 08 | [Female pin header for ESP32](https://www.conrad.fr/fr/p/econ-connect-barrette-femelle-standard-nbr-de-rangees-1-nombre-de-poles-par-rangee-22-blg1x22-1-pc-s-1492281.html) | 2 | 22 Pins | Conrad | 3.50 |
| 09 | [Heatshrink](https://www.conrad.fr/fr/p/assortiment-de-gaines-thermoretractables-2-1-tru-components-rps2-1570887-1570887.html) | 10 | 1.6 to 0.8 (Ø) (mm) | Conrad | 5.99 |
| 10 | [Cable sleeve](https://www.conrad.fr/fr/p/quadrios-25ca482-25ca482-gaine-tressee-noir-pet-30-a-40-mm-marchandise-vendue-au-metre-3449985.html) | 1 | Braided with scratch, 30-40 (Ø) (mm), 4 (L) (m) | Conrad | 8.49 |
| 11 | [M3 Heat insert](https://www.conrad.fr/fr/p/ruthex-broche-filetee-rx-m3x5-7-ge-m3x57-001-3398923.html) | 20 | 5.7mm (L) | Conrad | 9.99 |
| 12 | [GIM6010-8 Motor](https://steadywin-motor.com/products/built-in-star-gear-motor-motor-robot-joint-driver-actuator-controller-motor) | 2 | 12-24V, 95-242 (RPM), 5 (N.m), integrated planetary gearbox | SteadyWin | 163.16 |
| 13 | [GM3506 Motor](https://iflight-rc.eu/fr-be/products/ipower-gm3506-gimbal-motor-with-encoder) | 2 | 12V, 2149-2375 (RPM), 0.1 (N.m) | Iflight | 58.28 |
| 14 | [SimpleFOC Mini motor driver](https://a.aliexpress.com/_EHFpSQg) | 2 | 8-30V, 2.5 A Max output (see the note) | Aliexpress | 8.78 |
| 15 | [5V Buck regulator](https://fr.aliexpress.com/item/1005003880321464.html) | 1 | 96% efficiency, 3A rating | Aliexpress | 0.47 |
| 16 | [12V Buck regulator](https://fr.aliexpress.com/item/1005003880321464.html) *(not used yet)* | 2 | 96% efficiency, 3A rating | Aliexpress | 0.94 |
| 17 | [SN65HVD230 CAN transceiver](https://fr.aliexpress.com/item/1005005334841319.html) | 1 | 1Mbps max | Aliexpress | 1.05 |
| 18 | M3 Screws | 20 | Carbon steel | Aliexpress | 5.00 |
| 19 | 3D printed parts | 1 | PLA and TPU | Printed | 7.00 |
| 20 | [AS5048A Encoder](https://fr.aliexpress.com/item/1005009516781005.html) | 2 | 14 bits SPI/I2C | Aliexpress | 13.98 |

The price is for the quantity bought, which can be higher than the quantity used. The prices of the screws and of the 3D printed parts are approximate.

## Notes

- **Mass:** about 1.7 kg according to this list, with some approximate values. The assembled robot weighs 2.14 kg on a scale.
- **SimpleFOC Mini:** the seller gives 8 to 30 V, but the design files of version 1.0 give 8 to 24 V. Two full 3S batteries in series reach 25.2 V, so check the version of the board before using batteries.
- **GM3506:** its nominal voltage is 12 V. The drivers receive 24 V, and the firmware limits the motors to 7 V.
- **Equivalent parts:** other sellers work too, if the electrical characteristics, the chips and the pins are the same.
