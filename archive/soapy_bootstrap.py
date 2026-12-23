import SoapySDR
import numpy as np
import time

# Configuration
SAMPLE_RATE = 2.048e6
CENTER_FREQ = 126.0e6
GAIN = 40
BUFFER_SIZE = 4096  # Number of samples per read

# Connect to SoapySDR remote server: driver=seeder,seeder:driver=hackrf
sdr = SoapySDR.Device({"driver": "seeder", "seeder": "driver=rtlsdr"})

# Configure SDR settings
sdr.setSampleRate(SoapySDR.SOAPY_SDR_RX, 0, SAMPLE_RATE)
sdr.setFrequency(SoapySDR.SOAPY_SDR_RX, 0, CENTER_FREQ)
sdr.setGain(SoapySDR.SOAPY_SDR_RX, 0, GAIN)

# Setup stream
rx_stream = sdr.setupStream(SoapySDR.SOAPY_SDR_RX, SoapySDR.SOAPY_SDR_CF32)
#sdr.activateStream(rx_stream)

print(f"Setting up rx_stream at {SAMPLE_RATE} Hz")

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print("\nStopping...")
