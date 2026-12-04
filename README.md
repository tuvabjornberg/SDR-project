# SDR-project
SDR for wireless communication, with acceleration on FPGA with the USRP B210 Ettus board. 


# BASELINE
## Build
```
cp ~/SDR-project/baseline
cmake -S . -B build
cmake --build build
```
## Run
```
./build/sdr_tx
```

# OPT
## Build 
```
cp ~/SDR-project/opt
cmake -S . -B build
cmake --build build
```

## Run - 1 Computer
```
Usage normal run: ./txrx --tx-serial <TX_SERIAL> --tx_channels <1 or 2>--rx-serial <RX_SERIAL> --rx_channels <1 or 2> --label <TEXT> --input <FILEPATH or NUMBER>

Usage recording run: ./txrx --tx-serial <TX_SERIAL> --tx_channels <1 or 2>--rx-serial <RX_SERIAL> --rx_channels <1 or 2> --label <TEXT> --input <FILEPATH or NUMBER> --record

Usage replay run: ./txrx --replay <FILEPATH>

Options:
  --loopback                    Run a loopback test without SDR hardware
  --loopback-noise              Run loopback test with added noise
  --replay <FILEPATH>           Run a replay test of recorded IQ-samples, without SDR hardware, filepath to recording
  --record                      Record raw IQ-samples and save in file (default output directory is tests/recordings/--label)
  --payload-size                Payload size of each packet (default: 32 bytes)
  --tx-serial <SERIAL>          Specify the serial number of the TX SDR (default: 3199E7)
  --rx-serial <SERIAL>          Specify the serial number of the RX SDR (default: 3199F0)
  --tx-channels <NUMBER>        Number of TX channels, 1 channel = TX/RX A and 2 channels = TX/RX A & TX/RX B (default: 2)
  --rx-channels <NUMBER>        Number of RX channels, 1 channel = RX2 A and 2 channels = RX2 A & RX2 B (default: 2)
  --label <TEXT>                Experiment name stored in every CSV row
  --input <FILEPATH or NUMBER>  The filepath to the input file to transmit (.txt or .jpeg/.jpg) or the number of packets sent from a synthetic counter as data
  --output <FILEPATH>           Output directory (default: tests/outlog)

```

## Run 2 - Computers
### Transmitter
```
Usage: ./transmitter --tx-serial <TX_SERIAL> --tx-channels <NUMBER> --input <FILEPATH or NUMBER>

Options:
  --tx-serial <SERIAL>          Specify the serial number of the TX SDR (default: 3199E7)
  --tx-channels <NUMBER>        Number of TX channels, 1 channel = TX/RX A and 2 channels = TX/RX A & TX/RX B (default: 2)
  --input <FILEPATH or NUMBER>  The filepath to the input file to transmit (.txt or .jpeg/.jpg) or the number of packets sent from a synthetic counter as data

```
The transmitter has a 3 s delay once everything is set up before actually transmitting, when this message shows it's approprioate to start the receiver. 

### Receiver
```
Usage: ./receiver --rx-serial <RX_SERIAL> --rx-channels <NUMBER> --tx_channels <1 or 2> --label <TEXT> --input <NUMBER >

Options:
  --rx-serial <SERIAL>          Specify the serial number of the RX SDR (default: 3199F0)
  --rx-channels <NUMBER>        Number of RX channels, 1 channel = RX2 A and 2 channels = RX2 A & RX2 B (default: 2)
  --tx-channels <NUMBER>        Number of TX channels (only for logging siso, simo, mimo) (default: 2)
  --label <TEXT>                Experiment name stored in every CSV row
  --input <NUMBER>              The number of packets transmitted, will decide capture time
```