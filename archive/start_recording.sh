#!/bin/bash

CONFIG_FILE="rtl_airband.conf"

# Extract values from rtl-airband.conf
FREQ=$(awk -F'=' '/centerfreq/ {print $2}' $CONFIG_FILE | tr -d ' ')
RATE=$(awk -F'=' '/rate/ {print $2}' $CONFIG_FILE | tr -d ' ')
GAIN=$(awk -F'=' '/gain/ {print $2}' $CONFIG_FILE | tr -d ' ')
CHANNEL_FREQ=$(awk -F'=' '/channel_freq/ {print $2}' $CONFIG_FILE | tr -d ' ')

# Define output file names
TIMESTAMP=$(date +"%Y%m%d_%H%M%S")
IQ_FILE="/home/pi/recordings/iq_full_${TIMESTAMP}.wav"
CHANNEL_IQ_FILE="/home/pi/recordings/iq_channel_${TIMESTAMP}.wav"
AUDIO_FILE="/home/pi/recordings/audio_${TIMESTAMP}.wav"

# Graceful shutdown on SIGTERM (Python script termination)
trap 'echo "Terminating gracefully..."; kill $(jobs -p)' SIGTERM

FREQ_HZ=$(echo "($CHANNEL_FREQ - $FREQ)*1000000" | bc -l)

# Record full-bandwidth IQ data
rtl_sdr -f $FREQ -s $RATE -g $GAIN -T 127.0.0.1:1234 - | tee $IQ_FILE | \
    # csdr fir_decimate_cc 1 | csdr bandpass_fir_fft_cc $(($FREQ_HZ)) 5000 25000 $RATE | csdr convert_iq_to_wav_f $RATE > $CHANNEL_IQ_FILE &

wait
