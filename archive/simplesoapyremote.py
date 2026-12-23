import SoapySDR
import numpy as np
import time

# Configuration
REMOTE_ADDRESS = "tcp://127.0.0.1:55132"  # Change to your SoapySDRServer IP
SAMPLE_RATE = 2.048e6
CENTER_FREQ = 126.0e6
GAIN = 40
BUFFER_SIZE = 4096  # Number of samples per read

# Connect to SoapySDR remote server
sdr = SoapySDR.Device({"driver": "remote", "remote": REMOTE_ADDRESS})

# Configure SDR settings
#sdr.setSampleRate(SoapySDR.SOAPY_SDR_RX, 0, SAMPLE_RATE)
#sdr.setFrequency(SoapySDR.SOAPY_SDR_RX, 0, CENTER_FREQ)
#sdr.setGain(SoapySDR.SOAPY_SDR_RX, 0, GAIN)

# Setup stream
rx_stream = sdr.setupStream(SoapySDR.SOAPY_SDR_RX, SoapySDR.SOAPY_SDR_CS8)
#sdr.activateStream(rx_stream)

print(f"Receiving IQ samples from {REMOTE_ADDRESS} at {SAMPLE_RATE} Hz")

iq_file = open("recordings/full_bandwidth.iq", "wb")

try:
    i = 0
    while True:
        # Allocate buffer
        buff = np.array([0] * BUFFER_SIZE, np.int16)

        # Read samples
        sr = sdr.readStream(rx_stream, [buff], len(buff))
        if sr.ret > 0:
            iq_file.write(buff[:sr.ret].tobytes())
            i += 1

except KeyboardInterrupt:
    print("\nStopping...")
    print(i)
    #sdr.deactivateStream(rx_stream)
    #sdr.closeStream(rx_stream)
    iq_file.close()
