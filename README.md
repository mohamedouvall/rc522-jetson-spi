# RC522 RFID reader over SPI on Jetson Orin Nano

Use a 3.3 V MFRC522 breakout with the Jetson Orin Nano developer kit to read a four-byte tag UID or store up to 48 ASCII characters on a compatible MIFARE Classic 1K test tag. The C++17 program talks directly to Linux spidev.

## Wire the reader

Power down before connecting the module. The numbers below are **physical pins** on the J12 expansion header. On common RC522 boards the pin marked **SDA** serves as chip select in SPI mode.

```text
Jetson J12                         RC522 breakout
24  CS0   -----------------------  SDA / SS
23  Clock -----------------------  SCK
19  MOSI  -----------------------  MOSI
21  MISO  -----------------------  MISO
 1  3.3 V -----------------------  3.3 V
17  3.3 V -----------------------  RST (held high)
20  GND   -----------------------  GND
                                   IRQ (leave open)
```

[Interactive Jetson pinout](https://physicalfleet.io/pinout/jetson-orin-nano) · [NXP MFRC522 datasheet](https://www.nxp.com/docs/en/data-sheet/MFRC522.pdf)

## Enable SPI

Run `sudo /opt/nvidia/jetson-io/jetson-io.py`. Choose the 40-pin expansion header, configure its pins manually, enable SPI on pins 19, 21, 23 and 24, save, and reboot. Check the device nodes with `ls -l /dev/spidev*`. The program uses chip select 0 on `/dev/spidev0.0` at 1 MHz. Your account needs read and write access to that node. [NVIDIA expansion header guide](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/HR/ConfiguringTheJetsonExpansionHeaders.html)

## Build and run on the Jetson

```sh
sudo apt install g++ linux-libc-dev
g++ -std=c++17 -O2 -Wall -Wextra rc522.cpp -o rc522
./rc522
```

Start with **1 — Read UID** and present one tag. For a writable test tag using the factory sector key, select **3** to write text and **2** to read it back. Writing and clearing overwrite the contents of data blocks 8, 9 and 10. Use a spare tag you control. Select **5** to exit.

## Troubleshooting

- **Cannot open SPI device** — check the device node and its permissions after rebooting.
- **Invalid VersionReg response** — check chip select, clock, MOSI, MISO, shared ground and the 3.3 V connections. Opening the Linux device alone does not verify communication with the reader.
- **UID reads but text access fails** — confirm that the tag supports MIFARE Classic block access and uses the expected Key A on sector 2. This example handles four-byte UIDs.
