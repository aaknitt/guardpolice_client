#!/bin/bash

CONFIG_FILE="rtl_airband.conf"

# Extract values from rtl-airband.conf
FREQ=$(awk -F'=' '/centerfreq/ {print $2}' $CONFIG_FILE | tr -d ' ' | tr -d ';')
RATE=$(awk -F'=' '/rate/ {print $2}' $CONFIG_FILE | tr -d ' ' | tr -d ';')
GAIN=$(awk -F'=' '/gain/ {print $2}' $CONFIG_FILE | tr -d ' ' | tr -d ';')

FREQ_HZ=$(echo "$FREQ * 1000000" | bc -l)

rtl_tcp -a 0.0.0.0 -f $FREQ_HZ -s $RATE -g $GAIN -d 0
#rtl_tcp -a 127.0.0.1 -f $FREQ_HZ -s $RATE -g $GAIN -d 0