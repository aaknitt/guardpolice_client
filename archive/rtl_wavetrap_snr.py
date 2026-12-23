#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# SPDX-License-Identifier: GPL-3.0
#
# GNU Radio Python Flow Graph
# Title: WAVETRAP SNR-BASED RF RECORDER
# Author: Andy Knitt
# GNU Radio version: 3.10.9.2

from PyQt5 import Qt
from gnuradio import qtgui
from PyQt5 import QtCore
from PyQt5.QtCore import QObject, pyqtSlot
from datetime import datetime
from gnuradio import blocks
from gnuradio import filter
from gnuradio.filter import firdes
from gnuradio import gr
from gnuradio.fft import window
import sys
import signal
from PyQt5 import Qt
from argparse import ArgumentParser
from gnuradio.eng_arg import eng_float, intx
from gnuradio import eng_notation
from gnuradio import soapy
from gnuradio.fft import logpwrfft
import os
import tempfile
import sip
import time
import threading
import subprocess
import serial
from datetime import datetime, timezone
import shutil
import json
import functools
import logging
import numpy as np

from recording_stem_epochs import stem_epochs_open_and_gnss

_log = logging.getLogger("guardpolice.wavetrap")

# Lower = less host CPU. Was samp_rate/1000 (~2400 FFTs/s at 2.4MS/s).
_LOGPWR_FFT_FPS = 20.0
_GUI_FREQ_UPDATE_S = 0.20
_GUI_SNR_UPDATE_S = 0.15
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))

'''
Built on GNUradio 3.10
TO DO
- *Stop and start capture based on SNR trigger and release time
  - *New file for each capture
- *Automatically call script to created demodulated audio wav file after capture
- *Run on Pi
- SNR Threshold and release times configurable
- Add center frequency, sample rate, trigger frequency to file name
- Ungate 1 PPS pulse prior to release time
- Filename renamed to time of 1 PPS pulse
- AGC to address clipped audio with strong signals
- Improve squelch
  - debounce before opening?
  - something that adjusts more to recent noise floor rather than using all-time low value
- Cleanup to remove unused blocks from old SNR method (Probe1)


- Multichannel RX capability


'''

class rtl_wavetrap(gr.top_block, Qt.QWidget):

    def __init__(self):
        
        ##################################################
        # Parameters
        ##################################################
        from gp_config import load_config

        self.app_config = load_config()
        _up = self.app_config.get("upload")
        if isinstance(_up, dict) and _up.get("enabled"):
            _base = str(_up.get("base_url", "")).rstrip("/") or "(set upload.base_url)"
            _log.info(
                "GuardPolice upload enabled — POST to %s/v1/captures after each capture "
                "(see process_recording.py)",
                _base,
            )
        self._tune_offset_hz = float(self.app_config.get("tune_offset_hz", 400_000))
        self.serial_port = self.app_config['serial_port']
        self.rtl_serial = self.app_config['rtl_serial']
        self.gps_valid = False
        
        gr.top_block.__init__(self, "WAVETRAP SNR RF RECORDER", catch_exceptions=True)
        Qt.QWidget.__init__(self)
        self.setWindowTitle("WAVETRAP SNR RF RECORDER")
        qtgui.util.check_set_qss()
        try:
            self.setWindowIcon(Qt.QIcon.fromTheme('gnuradio-grc'))
        except BaseException as exc:
            _log.warning("Qt GUI: Could not set Icon: %s", exc)
        self.top_scroll_layout = Qt.QVBoxLayout()
        self.setLayout(self.top_scroll_layout)
        self.top_scroll = Qt.QScrollArea()
        self.top_scroll.setFrameStyle(Qt.QFrame.NoFrame)
        self.top_scroll_layout.addWidget(self.top_scroll)
        self.top_scroll.setWidgetResizable(True)
        self.top_widget = Qt.QWidget()
        self.top_scroll.setWidget(self.top_widget)
        self.top_layout = Qt.QVBoxLayout(self.top_widget)
        self.top_grid_layout = Qt.QGridLayout()
        self.top_layout.addLayout(self.top_grid_layout)
        self.settings = Qt.QSettings("GNU Radio", "rtl_wavetrap")
        

        try:
            geometry = self.settings.value("geometry")
            if geometry:
                self.restoreGeometry(geometry)
        except BaseException as exc:
            _log.warning("Qt GUI: Could not restore geometry: %s", exc)
        
        
        
        
        # Configure the COM port and settings
        #self.com_port = "COM5"  # Replace with the appropriate COM port
        self.serial_baud_rate = 9600   # Replace with the appropriate baud rate
        self.serial_timeout = 0        # Timeout in seconds - set to return immediately - no blocking
        self.serial_buffer = b''
        _log.info("GPS serial port: %s", self.serial_port)
        self.ser = serial.Serial(self.serial_port, self.serial_baud_rate, timeout=self.serial_timeout)

        # Bytes to send
        self.turn_pps_off = bytes([
            0xB5, 0x62, 0x06, 0x31, 0x20, 0x00, 0x00, 0x01, 
            0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x01, 0x00, 
            0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
            0x00, 0x00, 0xEF, 0x00, 0x00, 0x00, 0x8E, 0xC6
        ]) #leave enabled but with no pulse.  When disabled pin goes high which we don't want - it will enable PIN diode.
        
        
        '''
        # UBX-CFG-TP5: 1 Hz, 5% duty
        self.turn_pps_on = bytes([
            0xB5, 0x62, 0x06, 0x31, 0x20, 0x00, 0x00, 0x01,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
            0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0xCC, 0xCC,
            0xCC, 0x0C, 0xCC, 0xCC, 0xCC, 0x0C, 0x00, 0x00,
            0x00, 0x00, 0xEF, 0x00, 0x00, 0x00, 0x29, 0x02,
        ])
        '''
        # UBX-CFG-TP5: 1 Hz, 10% duty
        self.turn_pps_on = bytes([
            0xB5, 0x62, 0x06, 0x31, 0x20, 0x00, 0x00, 0x01,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
            0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x99, 0x99,
            0x99, 0x19, 0x99, 0x99, 0x99, 0x19, 0x00, 0x00,
            0x00, 0x00, 0xEF, 0x00, 0x00, 0x00, 0x11, 0x96,
        ])
        

        '''
        self.turn_pps_on = bytes([
            0xB5, 0x62, 0x06, 0x31, 0x20 ,0x00, 0x00, 0x01,
            0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x01, 0x00,
            0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x9A, 0x99, 0x99, 0x19, 0x00, 0x00,
            0x00, 0x00, 0xEF, 0x00, 0x00, 0x00, 0x69, 0xA4
        ]) #10 Hz 10% duty cycle
        '''

        
        
         ##################################################
        # Parameters
        ##################################################

        self.ser.write(self.turn_pps_off)
        self.pps_off_cmd_time = time.time()
        
        

        ##################################################
        # Variables
        ##################################################
        self.gui_samp_rate = gui_samp_rate = 2400000.0
        self.gui_gain = gui_gain = self.app_config['gain']
        #self.center_freq = freq = 162e6
        self.center_freq = center_freq = float(self.app_config["freq"]) * 1e6 - self._tune_offset_hz
        self.variable_low_pass_filter_taps_0 = variable_low_pass_filter_taps_0 = firdes.low_pass(1.0, gui_samp_rate, 10000,30000, window.WIN_HAMMING, 6.76)
        self.timestamp = timestamp = datetime.fromtimestamp(time.time()).strftime('%Y_%m_%d_%H:%M:%S')
        self.str_center_freq = str_center_freq = str(center_freq)
        self.rootdir = rootdir = str(os.path.expanduser("~")+"\\")
        self.record_file_path = record_file_path = "data\\"
        # wavfile_sink opens this path at flowgraph start; real captures use .open(wav_file_name).
        self._wav_idle_path = os.path.join(
            tempfile.gettempdir(),
            f"wavetrap_iq_idle_{os.getpid()}_{int(time.time() * 1000) % 1_000_000_000}.wav",
        )
        self.filename = filename = self._wav_idle_path
        self.Probe1 = Probe1 = -100
        self.Probe2 = Probe2 = -100
        self.wav_file_name = wav_file_name = 'test1.wav'
        self.last_record_time = last_record_time = 0
        self.recording = recording = 'Idle'
        self.min_sig_dB = 100
        self.fft_size = fft_size = 1024
        self.fft_bin_of_interest = int(round(((self.app_config['freq']*1e6 - (self.center_freq - (self.gui_samp_rate/2)))/(gui_samp_rate/fft_size))))

        ##################################################
        # Blocks
        ##################################################

        self.tabs = Qt.QTabWidget()
        self.tabs_widget_0 = Qt.QWidget()
        self.tabs_layout_0 = Qt.QBoxLayout(Qt.QBoxLayout.TopToBottom, self.tabs_widget_0)
        self.tabs_grid_layout_0 = Qt.QGridLayout()
        self.tabs_layout_0.addLayout(self.tabs_grid_layout_0)
        self.tabs.addTab(self.tabs_widget_0, 'Tab 0')
        self.top_grid_layout.addWidget(self.tabs, 0, 0, 7, 4)
        for r in range(0, 7):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(0, 4):
            self.top_grid_layout.setColumnStretch(c, 1)
        # Create the options list
        self._gui_samp_rate_options = [1024000.0, 1536000.0, 1792000.0, 1920000.0, 2048000.0, 2160000.0, 2400000.0, 2560000.0, 2880000.0, 3200000.0, 5000000.0, 10000000.0, 15000000.0, 20000000.0, 25000000.0, 30000000.0, 35000000.0, 40000000.0, 45000000.0, 50000000.0, 55000000.0]
        # Create the labels list
        self._gui_samp_rate_labels = ['1.02MHz', '1.54MHz', '1.79MHz', '1.92MHz', '2.05MHz', '2.16MHz', '2.4MHz','2.56MHz', '2.88MHz', '3.2MHz', '5.0MHz', '10.0MHz', '15.0MHz', '20MHz', '25.0MHz', '30.0MHz', '35.0MHz', '40.0MHz', '45.0MHz', '50.0MHz', '55.0MHz']
        # Create the combo box
        self._gui_samp_rate_tool_bar = Qt.QToolBar(self)
        self._gui_samp_rate_tool_bar.addWidget(Qt.QLabel("SAMPLE RATE" + ": "))
        self._gui_samp_rate_combo_box = Qt.QComboBox()
        self._gui_samp_rate_tool_bar.addWidget(self._gui_samp_rate_combo_box)
        for _label in self._gui_samp_rate_labels: self._gui_samp_rate_combo_box.addItem(_label)
        self._gui_samp_rate_callback = lambda i: Qt.QMetaObject.invokeMethod(self._gui_samp_rate_combo_box, "setCurrentIndex", Qt.Q_ARG("int", self._gui_samp_rate_options.index(i)))
        self._gui_samp_rate_callback(self.gui_samp_rate)
        self._gui_samp_rate_combo_box.currentIndexChanged.connect(
            lambda i: self.set_gui_samp_rate(self._gui_samp_rate_options[i]))
        # Create the radio buttons
        self.tabs_grid_layout_0.addWidget(self._gui_samp_rate_tool_bar, 0, 1, 1, 1)
        for r in range(0, 1):
            self.tabs_grid_layout_0.setRowStretch(r, 1)
        for c in range(1, 2):
            self.tabs_grid_layout_0.setColumnStretch(c, 1)
        self._gui_gain_range = qtgui.Range(0, 49.6, 1, 40.0, 200)
        self._gui_gain_win = qtgui.RangeWidget(self._gui_gain_range, self.set_gui_gain, "RX Gain", "counter_slider", float, QtCore.Qt.Horizontal)
        self.tabs_grid_layout_0.addWidget(self._gui_gain_win, 0, 0, 1, 1)
        for r in range(0, 1):
            self.tabs_grid_layout_0.setRowStretch(r, 1)
        for c in range(0, 1):
            self.tabs_grid_layout_0.setColumnStretch(c, 1)
        self.SNR_dB = blocks.probe_signal_f()
        self.sig_dB = blocks.probe_signal_f()
        self.soapy_rtlsdr_source_0 = None
        dev = 'driver=rtlsdr'
        stream_args = 'bufflen=16384'
        tune_args = ['']
        settings = ['']

        def _set_soapy_rtlsdr_source_0_gain_mode(channel, agc):
            self.soapy_rtlsdr_source_0.set_gain_mode(channel, agc)
            if not agc:
                  self.soapy_rtlsdr_source_0.set_gain(channel, self._soapy_rtlsdr_source_0_gain_value)
        self.set_soapy_rtlsdr_source_0_gain_mode = _set_soapy_rtlsdr_source_0_gain_mode

        def _set_soapy_rtlsdr_source_0_gain(channel, name, gain):
            self._soapy_rtlsdr_source_0_gain_value = gain
            if not self.soapy_rtlsdr_source_0.get_gain_mode(channel):
                self.soapy_rtlsdr_source_0.set_gain(channel, gain)
        self.set_soapy_rtlsdr_source_0_gain = _set_soapy_rtlsdr_source_0_gain

        def _set_soapy_rtlsdr_source_0_bias(bias):
            if 'biastee' in self._soapy_rtlsdr_source_0_setting_keys:
                self.soapy_rtlsdr_source_0.write_setting('biastee', bias)
        self.set_soapy_rtlsdr_source_0_bias = _set_soapy_rtlsdr_source_0_bias
        
        device_args = 'biastee=True'
        if self.rtl_serial != 'None':
            device_args += f",serial={self.rtl_serial}"
        self.soapy_rtlsdr_source_0 = soapy.source(dev, "fc32", 1, device_args,
                                  stream_args, tune_args, settings)

        self._soapy_rtlsdr_source_0_setting_keys = [a.key for a in self.soapy_rtlsdr_source_0.get_setting_info()]

        self.soapy_rtlsdr_source_0.set_sample_rate(0, gui_samp_rate)
        self.soapy_rtlsdr_source_0.set_frequency(0, center_freq)
        self.soapy_rtlsdr_source_0.set_frequency_correction(0, 0)
        self.set_soapy_rtlsdr_source_0_bias(bool(False))
        self._soapy_rtlsdr_source_0_gain_value = gui_gain
        # Use manual gain to keep capture headroom predictable.
        self.set_soapy_rtlsdr_source_0_gain_mode(0, bool(False))
        self.set_soapy_rtlsdr_source_0_gain(0, 'TUNER', gui_gain)
        self.qtgui_number_sink_0_0_0_0 = qtgui.number_sink(
            gr.sizeof_float,
            0,
            qtgui.NUM_GRAPH_HORIZ,
            1,
            None # parent
        )
        self.qtgui_number_sink_0_0_0_0.set_update_time(_GUI_SNR_UPDATE_S)
        self.qtgui_number_sink_0_0_0_0.set_title("SNR")

        labels = ['', '', '', '', '',
            '', '', '', '', '']
        units = ['', '', '', '', '',
            '', '', '', '', '']
        colors = [("black", "black"), ("black", "black"), ("black", "black"), ("black", "black"), ("black", "black"),
            ("black", "black"), ("black", "black"), ("black", "black"), ("black", "black"), ("black", "black")]
        factor = [1, 1, 1, 1, 1,
            1, 1, 1, 1, 1]

        for i in range(1):
            self.qtgui_number_sink_0_0_0_0.set_min(i, 0)
            self.qtgui_number_sink_0_0_0_0.set_max(i, 100)
            self.qtgui_number_sink_0_0_0_0.set_color(i, colors[i][0], colors[i][1])
            if len(labels[i]) == 0:
                self.qtgui_number_sink_0_0_0_0.set_label(i, "Data {0}".format(i))
            else:
                self.qtgui_number_sink_0_0_0_0.set_label(i, labels[i])
            self.qtgui_number_sink_0_0_0_0.set_unit(i, units[i])
            self.qtgui_number_sink_0_0_0_0.set_factor(i, factor[i])

        self.qtgui_number_sink_0_0_0_0.enable_autoscale(False)
        self._qtgui_number_sink_0_0_0_0_win = sip.wrapinstance(self.qtgui_number_sink_0_0_0_0.qwidget(), Qt.QWidget)
        self.top_layout.addWidget(self._qtgui_number_sink_0_0_0_0_win)
        self.qtgui_freq_sink_x_0 = qtgui.freq_sink_c(
            8192, #size
            window.WIN_BLACKMAN_hARRIS, #wintype
            center_freq, #fc
            gui_samp_rate, #bw
            "", #name
            1,
            None # parent
        )
        self.qtgui_freq_sink_x_0.set_update_time(_GUI_FREQ_UPDATE_S)
        self.qtgui_freq_sink_x_0.set_y_axis((-140), 10)
        self.qtgui_freq_sink_x_0.set_y_label('Relative Gain', 'dB')
        self.qtgui_freq_sink_x_0.set_trigger_mode(qtgui.TRIG_MODE_FREE, 0.0, 0, "")
        self.qtgui_freq_sink_x_0.enable_autoscale(False)
        self.qtgui_freq_sink_x_0.enable_grid(False)
        self.qtgui_freq_sink_x_0.set_fft_average(1.0)
        self.qtgui_freq_sink_x_0.enable_axis_labels(True)
        self.qtgui_freq_sink_x_0.enable_control_panel(False)
        self.qtgui_freq_sink_x_0.set_fft_window_normalized(False)



        labels = ['', '', '', '', '',
            '', '', '', '', '']
        widths = [1, 1, 1, 1, 1,
            1, 1, 1, 1, 1]
        colors = ["blue", "red", "green", "black", "cyan",
            "magenta", "yellow", "dark red", "dark green", "dark blue"]
        alphas = [1.0, 1.0, 1.0, 1.0, 1.0,
            1.0, 1.0, 1.0, 1.0, 1.0]

        for i in range(1):
            if len(labels[i]) == 0:
                self.qtgui_freq_sink_x_0.set_line_label(i, "Data {0}".format(i))
            else:
                self.qtgui_freq_sink_x_0.set_line_label(i, labels[i])
            self.qtgui_freq_sink_x_0.set_line_width(i, widths[i])
            self.qtgui_freq_sink_x_0.set_line_color(i, colors[i])
            self.qtgui_freq_sink_x_0.set_line_alpha(i, alphas[i])

        self._qtgui_freq_sink_x_0_win = sip.wrapinstance(self.qtgui_freq_sink_x_0.qwidget(), Qt.QWidget)
        self.tabs_grid_layout_0.addWidget(self._qtgui_freq_sink_x_0_win, 2, 0, 5, 4)
        for r in range(2, 7):
            self.tabs_grid_layout_0.setRowStretch(r, 1)
        for c in range(0, 4):
            self.tabs_grid_layout_0.setColumnStretch(c, 1)
        self.qtgui_edit_box_msg_0_0 = qtgui.edit_box_msg(qtgui.FLOAT, str(center_freq), 'Freq', True, True, 'freq', None)
        self._qtgui_edit_box_msg_0_0_win = sip.wrapinstance(self.qtgui_edit_box_msg_0_0.qwidget(), Qt.QWidget)
        self.tabs_grid_layout_0.addWidget(self._qtgui_edit_box_msg_0_0_win, 1, 0, 1, 1)
        for r in range(1, 2):
            self.tabs_grid_layout_0.setRowStretch(r, 1)
        for c in range(0, 1):
            self.tabs_grid_layout_0.setColumnStretch(c, 1)
        self.logpwrfft_x_0 = logpwrfft.logpwrfft_c(
            sample_rate=gui_samp_rate,
            fft_size=self.fft_size,
            ref_scale=2,
            frame_rate=_LOGPWR_FFT_FPS,
            avg_alpha=1.0,
            average=False,
            shift=True)
        self.center_freq_xlating_fir_filter_xxx_0_0 = filter.freq_xlating_fir_filter_ccc(1, variable_low_pass_filter_taps_0, self._tune_offset_hz, gui_samp_rate)
        self.blocks_wavfile_sink_0 = blocks.wavfile_sink(
            filename,
            2,
            int(gui_samp_rate),
            blocks.FORMAT_WAV,
            blocks.FORMAT_PCM_16,
            False
            )
        self.blocks_sub_xx_0 = blocks.sub_ff(1)
        self.blocks_selector_0 = blocks.selector(gr.sizeof_gr_complex*1,0,0)
        self.blocks_selector_0.set_enabled(False)
        self.blocks_null_sink_0 = blocks.null_sink(gr.sizeof_gr_complex*1)
        self.blocks_nlog10_ff_0_0 = blocks.nlog10_ff(1, 1, 0)
        self.blocks_nlog10_ff_0 = blocks.nlog10_ff(1, 1, 0)
        self.blocks_nlog10_ff_1 = blocks.nlog10_ff(1, 1, 0)
        self.blocks_probe_signal_vx_0 = blocks.probe_signal_vf(self.fft_size)
        self.blocks_multiply_const_vxx_0_1_0 = blocks.multiply_const_ff((1/gui_samp_rate))
        self.blocks_multiply_const_vxx_0_1 = blocks.multiply_const_ff((1/10000))
        self.blocks_multiply_const_vxx_0_0 = blocks.multiply_const_ff(10)
        self.blocks_multiply_const_vxx_0 = blocks.multiply_const_ff(10)
        self.blocks_multiply_const_vxx_1 = blocks.multiply_const_ff(10)
        self.blocks_msgpair_to_var_0 = blocks.msg_pair_to_var(self.set_freq)
        self.blocks_moving_average_xx_0_0 = blocks.moving_average_ff(10000, (1/10000), 4000, 1)
        self.blocks_moving_average_xx_1 = blocks.moving_average_ff(10000, (1/10000), 4000, 1)
        self.blocks_complex_to_mag_squared_0_0 = blocks.complex_to_mag_squared(1)
        self.blocks_complex_to_mag_squared_0 = blocks.complex_to_mag_squared(1)
        self.blocks_complex_to_float_0 = blocks.complex_to_float(1)
        def _Probe1_probe():
            while True:
                val = self.SNR_dB.level()
                try:
                    try:
                        self.doc.add_next_tick_callback(functools.partial(self.set_Probe1,val))
                    except AttributeError:
                        self.set_Probe1(val)
                except AttributeError:
                    pass
                time.sleep(1.0 / (10))
        _Probe1_thread = threading.Thread(target=_Probe1_probe)
        _Probe1_thread.daemon = True
        _Probe1_thread.start()
        def _Probe2_probe():
            while True:
                val = self.sig_dB.level()
                try:
                    try:
                        self.doc.add_next_tick_callback(functools.partial(self.set_Probe2,val))
                    except AttributeError:
                        self.set_Probe2(val)
                except AttributeError:
                    pass
                time.sleep(1.0 / (10))
        _Probe2_thread = threading.Thread(target=_Probe2_probe)
        _Probe2_thread.daemon = True
        _Probe2_thread.start()

        # Sample-loss watchdog state. Compares samples produced by the SDR source
        # vs wall-clock at our configured rate. Per-recording variants compare
        # the wavfile sink's input-count vs wall-clock between open() and close().
        # See _sample_watchdog_loop and the timer_function open/close hooks.
        self._wd_period_s = 1.0          # poll interval
        self._wd_warn_window_ms = 1.0    # log WARN if a single window misses by >this
        self._wd_warn_cum_ms = 5.0       # log WARN at close if cumulative miss exceeds
        self._wd_session_t0: float | None = None
        self._wd_session_n0: int | None = None
        self._wd_last_t: float | None = None
        self._wd_last_src_n: int | None = None
        self._wd_warn_cooldown_until: float = 0.0
        self._wav_open_wall_t: float | None = None
        self._wav_open_sink_n: int | None = None
        self._wav_open_src_n: int | None = None
        self._sample_watchdog_stop = threading.Event()
        self._sample_watchdog_thread = threading.Thread(
            target=self._sample_watchdog_loop, daemon=True
        )
        self._sample_watchdog_thread.start()


        ##################################################
        # Connections
        ##################################################
        self.msg_connect((self.qtgui_edit_box_msg_0_0, 'msg'), (self.blocks_msgpair_to_var_0, 'inpair'))
        self.msg_connect((self.qtgui_edit_box_msg_0_0, 'msg'), (self.qtgui_freq_sink_x_0, 'freq'))
        self.msg_connect((self.qtgui_freq_sink_x_0, 'freq'), (self.qtgui_edit_box_msg_0_0, 'val'))
        self.connect((self.blocks_complex_to_float_0, 0), (self.blocks_wavfile_sink_0, 0))
        self.connect((self.blocks_complex_to_float_0, 1), (self.blocks_wavfile_sink_0, 1))
        self.connect((self.blocks_complex_to_mag_squared_0, 0), (self.blocks_multiply_const_vxx_0_1, 0))
        self.connect((self.blocks_complex_to_mag_squared_0, 0), (self.blocks_nlog10_ff_1, 0))
        self.connect((self.blocks_nlog10_ff_1, 0), (self.blocks_multiply_const_vxx_1, 0))
        self.connect((self.blocks_multiply_const_vxx_1, 0),(self.blocks_moving_average_xx_1, 0))
        self.connect((self.blocks_moving_average_xx_1, 0), (self.sig_dB, 0))
        self.connect((self.blocks_complex_to_mag_squared_0_0, 0), (self.blocks_multiply_const_vxx_0_1_0, 0))
        self.connect((self.blocks_moving_average_xx_0_0, 0), (self.SNR_dB, 0))
        self.connect((self.blocks_moving_average_xx_0_0, 0), (self.qtgui_number_sink_0_0_0_0, 0))
        self.connect((self.blocks_multiply_const_vxx_0, 0), (self.blocks_sub_xx_0, 0))
        self.connect((self.blocks_multiply_const_vxx_0_0, 0), (self.blocks_sub_xx_0, 1))
        self.connect((self.blocks_multiply_const_vxx_0_1, 0), (self.blocks_nlog10_ff_0, 0))
        self.connect((self.blocks_multiply_const_vxx_0_1_0, 0), (self.blocks_nlog10_ff_0_0, 0))
        self.connect((self.blocks_nlog10_ff_0, 0), (self.blocks_multiply_const_vxx_0, 0))
        self.connect((self.blocks_nlog10_ff_0_0, 0), (self.blocks_multiply_const_vxx_0_0, 0))
        self.connect((self.blocks_selector_0, 0), (self.blocks_complex_to_float_0, 0))
        self.connect((self.blocks_selector_0, 1), (self.blocks_null_sink_0, 0))
        #self.blocks_selector_0.set_output_index(1)  #null sink by default
        self.connect((self.blocks_sub_xx_0, 0), (self.blocks_moving_average_xx_0_0, 0))
        self.connect((self.center_freq_xlating_fir_filter_xxx_0_0, 0), (self.blocks_complex_to_mag_squared_0, 0))
        self.connect((self.logpwrfft_x_0, 0), (self.blocks_probe_signal_vx_0, 0))
        self.connect((self.soapy_rtlsdr_source_0, 0), (self.blocks_complex_to_mag_squared_0_0, 0))
        self.connect((self.soapy_rtlsdr_source_0, 0), (self.blocks_selector_0, 0))
        self.connect((self.soapy_rtlsdr_source_0, 0), (self.logpwrfft_x_0, 0))
        #self.connect((self.center_freq_xlating_fir_filter_xxx_0_0, 0), (self.blocks_selector_0, 0))  #since we're saving at full sample rate, might as well save full BW for easier 1PPS correllation
        self.connect((self.soapy_rtlsdr_source_0, 0), (self.center_freq_xlating_fir_filter_xxx_0_0, 0))
        self.connect((self.soapy_rtlsdr_source_0, 0), (self.qtgui_freq_sink_x_0, 0))


    def closeEvent(self, event):
        self.settings = Qt.QSettings("GNU Radio", "rtl_wavetrap")
        self.settings.setValue("geometry", self.saveGeometry())
        try:
            self._sample_watchdog_stop.set()
        except Exception:
            pass
        self.stop()
        self.wait()
        idle = getattr(self, "_wav_idle_path", None)
        if idle and os.path.isfile(idle):
            try:
                os.remove(idle)
            except OSError:
                pass

        event.accept()

    def get_gui_samp_rate(self):
        return self.gui_samp_rate

    def set_gui_samp_rate(self, gui_samp_rate):
        self.gui_samp_rate = gui_samp_rate
        self.set_filename(str(int(self.center_freq))+"Hz_"+str(int(self.gui_samp_rate))+"sps_"+str(self.gui_gain)+"dB_")
        self._gui_samp_rate_callback(self.gui_samp_rate)
        self.set_variable_low_pass_filter_taps_0(firdes.low_pass(1.0, self.gui_samp_rate, 10000, 30000, window.WIN_HAMMING, 6.76))
        self.blocks_multiply_const_vxx_0_1_0.set_k((1/self.gui_samp_rate))
        self.qtgui_freq_sink_x_0.set_frequency_range(self.center_freq, self.gui_samp_rate)
        self.soapy_rtlsdr_source_0.set_sample_rate(0, self.gui_samp_rate)

    def get_gui_gain(self):
        return self.gui_gain

    def set_gui_gain(self, gui_gain):
        self.gui_gain = gui_gain
        self.set_filename(str(int(self.center_freq))+"Hz_"+str(int(self.gui_samp_rate))+"sps_"+str(self.gui_gain)+"dB_")
        self.set_soapy_rtlsdr_source_0_gain(0, 'TUNER', self.gui_gain)

    def get_freq(self):
        return self.center_freq

    def set_freq(self, freq):
        self.center_freq = freq
        ch_hz = float(self.app_config["freq"]) * 1e6 - float(freq)
        self.center_freq_xlating_fir_filter_xxx_0_0.set_center_freq(ch_hz)
        self.set_filename(str(int(self.center_freq))+"Hz_"+str(int(self.gui_samp_rate))+"sps_"+str(self.gui_gain)+"dB_")
        self.set_str_freq(str(self.center_freq))
        self.qtgui_freq_sink_x_0.set_frequency_range(self.center_freq, self.gui_samp_rate)
        self.soapy_rtlsdr_source_0.set_frequency(0, self.center_freq)

    def get_variable_low_pass_filter_taps_0(self):
        return self.variable_low_pass_filter_taps_0

    def set_variable_low_pass_filter_taps_0(self, variable_low_pass_filter_taps_0):
        self.variable_low_pass_filter_taps_0 = variable_low_pass_filter_taps_0
        self.center_freq_xlating_fir_filter_xxx_0_0.set_taps(self.variable_low_pass_filter_taps_0)

    def get_timestamp(self):
        return self.timestamp

    def set_timestamp(self, timestamp):
        self.timestamp = timestamp

    def get_str_freq(self):
        return self.str_center_freq

    def set_str_freq(self, str_freq):
        self.str_center_freq = str_freq

    def get_rootdir(self):
        return self.rootdir

    def set_rootdir(self, rootdir):
        self.rootdir = rootdir

    def get_record_file_path(self):
        return self.record_file_path

    def set_record_file_path(self, record_file_path):
        self.record_file_path = record_file_path

    def get_filename(self):
        return self.filename

    def set_filename(self, filename):
        self.filename = filename

    def get_Probe1(self):
        return self.Probe1

    def set_Probe1(self, Probe1):
        self.Probe1 = Probe1

    def set_wav_file_name(self, fname):
        self.wav_file_name = fname
    
    

    # Function to parse the $GPRMC sentence
    def parse_gnrmc_sentence(self, sentence):
        fields = sentence.split(',')
        # Ensure that necessary fields are present
        if len(fields) < 11:
            return None

        try:
            # Navigation status: must be 'A' (valid); 'V' = void — do not anchor on it.
            # Without this we only inferred "valid" from datetime parsing succeeding.
            status = fields[2].strip().upper() if len(fields) > 2 else ""
            if status != "A":
                return -1

            # Extract time and date from fields
            time_str = fields[1]  # HHMMSS.SSS
            date_str = fields[9]  # DDMMYY

            # If either time or date is missing, return None
            if not time_str or not date_str:
                return None
            
            # Parse the time
            time_obj = datetime.strptime(time_str, '%H%M%S.%f')
            
            # Parse the date (DDMMYY) and combine with time
            date_obj = datetime.strptime(date_str, '%d%m%y')
            
            # Combine the date and time into a single datetime object
            combined_datetime = datetime(
                year=date_obj.year, 
                month=date_obj.month, 
                day=date_obj.day,
                hour=time_obj.hour,
                minute=time_obj.minute,
                second=time_obj.second,
                microsecond=time_obj.microsecond
            )
            combined_datetime = combined_datetime.replace(tzinfo=timezone.utc)
            # Convert to Unix timestamp
            unix_timestamp = int(combined_datetime.timestamp())
            
            return unix_timestamp

        except ValueError:
            # If there's a parsing error (e.g., invalid time or date format), return None
            return -1

    def extract_last_gnrmc_from_buffer(self, serial_buffer: bytes):
        data = serial_buffer.decode("ascii", errors="ignore")
        gnrmc_start = data.rfind("$GNRMC")
        if gnrmc_start == -1:
            return None
        gnrmc_end = data.find("\r\n", gnrmc_start)
        if gnrmc_end == -1:
            return None
        return self.parse_gnrmc_sentence(data[gnrmc_start:gnrmc_end])
    
    def average_excluding_largest(self, values, N: int) -> float:
        """Mean of all but the N largest (for noise floor under strong carriers). O(n) vs sort O(n log n)."""
        a = np.asarray(values, dtype=np.float32)
        n = a.size
        if N >= n or n == 0:
            return 0.0
        keep = n - N
        if keep <= 0:
            return 0.0
        # k-th = keep smallest end up in a[:k+1] after partition at index k
        k = keep - 1
        return float(np.mean(np.partition(a, k)[:keep]))

    def _src_nitems_written(self) -> int | None:
        """Total complex samples produced by the SDR source since flowgraph start, or None if unavailable."""
        try:
            return int(self.soapy_rtlsdr_source_0.nitems_written(0))
        except Exception:
            return None

    def _wavsink_nitems_read(self) -> int | None:
        """Total float-frames consumed by the WAV sink on its first input port (= stereo frames written)."""
        try:
            return int(self.blocks_wavfile_sink_0.nitems_read(0))
        except Exception:
            return None

    def _sample_watchdog_loop(self) -> None:
        """
        Continuous SDR source-vs-wall-clock sample-rate watchdog.

        Why: a sample-rate mismatch between two receivers (or device-side USB
        overruns that librtlsdr did not surface) causes events recorded by the
        two stations to drift over the length of the file. This thread compares
        ``soapy_rtlsdr_source_0.nitems_written(0)`` to ``elapsed * gui_samp_rate``
        and logs:
          - a per-second window WARN if the source falls behind wall-clock by
            more than ``_wd_warn_window_ms`` (default 1.0 ms) within a window;
          - a periodic INFO with cumulative drift since arming (every ~10 s).

        Arming waits until the source has produced at least 0.5 s of samples,
        so we don't false-trigger during flowgraph startup.
        """
        period = float(self._wd_period_s)
        log_period_s = 10.0
        last_info_t = 0.0
        while not self._sample_watchdog_stop.wait(period):
            try:
                fs = float(self.gui_samp_rate)
                if fs <= 0:
                    continue
                now = time.time()
                n_src = self._src_nitems_written()
                if n_src is None:
                    continue
                if self._wd_session_t0 is None:
                    if n_src > int(fs * 0.5):
                        self._wd_session_t0 = now
                        self._wd_session_n0 = n_src
                        self._wd_last_t = now
                        self._wd_last_src_n = n_src
                        _log.info(
                            "sample watchdog armed: t0=%.6f src_n0=%d fs=%.0f",
                            now, n_src, fs,
                        )
                    continue
                last_t = self._wd_last_t
                last_n = self._wd_last_src_n
                if last_t is None or last_n is None:
                    self._wd_last_t = now
                    self._wd_last_src_n = n_src
                    continue
                dt = now - last_t
                dn = n_src - last_n
                expected = dt * fs
                miss_samples = expected - dn
                miss_ms = (miss_samples / fs) * 1000.0
                t_total = now - float(self._wd_session_t0)
                n_total = n_src - int(self._wd_session_n0 or 0)
                cum_miss_samples = (t_total * fs) - n_total
                cum_miss_ms = (cum_miss_samples / fs) * 1000.0
                if abs(miss_ms) > float(self._wd_warn_window_ms) and now > self._wd_warn_cooldown_until:
                    _log.warning(
                        "sample watchdog: window dt=%.3fs dn=%d expected=%.0f "
                        "miss=%+.3f ms; cumulative since arm: t=%.3fs n=%d "
                        "miss=%+.3f ms (effective rate=%.6f Hz vs configured=%.0f Hz)",
                        dt, dn, expected, miss_ms, t_total, n_total, cum_miss_ms,
                        (n_total / t_total) if t_total > 0 else 0.0, fs,
                    )
                    self._wd_warn_cooldown_until = now + 5.0
                if (now - last_info_t) >= log_period_s:
                    _log.info(
                        "sample watchdog: src_n=%d t=%.3fs cum_miss=%+.3f ms "
                        "eff_rate=%.6f Hz",
                        n_total, t_total, cum_miss_ms,
                        (n_total / t_total) if t_total > 0 else 0.0,
                    )
                    last_info_t = now
                self._wd_last_t = now
                self._wd_last_src_n = n_src
            except Exception as exc:
                _log.exception("sample watchdog error: %s", exc)

    def timer_function(self):
        self.serial_buffer += self.ser.read(1000)
        #print(self.serial_buffer)
        parsed_gnrmc = self.extract_last_gnrmc_from_buffer(self.serial_buffer)
        #print(parsed_gnrmc)
        if parsed_gnrmc:
            self.serial_buffer = b''
            if parsed_gnrmc != -1:
                self.gps_valid = True
            else:
                self.gps_valid = False
        #print(self.SNR_dB.level())
        noise_floor_level = self.average_excluding_largest(self.blocks_probe_signal_vx_0.level(),int(self.fft_size/10))
        sig_level = self.blocks_probe_signal_vx_0.level()[self.fft_bin_of_interest]
        snr = sig_level - noise_floor_level
        #if self.sig_dB.level() < self.min_sig_dB and self.recording != '1PPS_ON' and self.recording != '1PPS_OFF' and time.time() - self.pps_off_cmd_time > 1:
        #    self.min_sig_dB = self.sig_dB.level()
            
        #print("SNR:",round(self.sig_dB.level() - self.min_sig_dB,1)," dB")
        #if self.sig_dB.level()>self.min_sig_dB + 10 and (self.recording == 'Idle' or self.recording == 'Active'):
        if snr > self.app_config['snr_threshold_db'] and (self.recording == 'Idle' or self.recording == 'Active'):
            self.last_record_time = time.time()
            if self.recording == 'Idle':
                self.ser.write(self.turn_pps_off)
                self.recording = 'Active'
                # Reset the per-recording PPS-present flag. Will stay True
                # for a normal cycle that reaches 1PPS_ON, and gets flipped
                # to False if we have to bail Active→1PPS_OFF without a
                # valid GPS fix. The flag is read in the 1PPS_OFF branch
                # when writing the rx_sidecar.
                self._pps_pulse_present = True
                self.set_wav_file_name('recordings/'+str(int(time.time())) + '.wav')
                self.blocks_wavfile_sink_0.open(self.wav_file_name)
                idle = getattr(self, "_wav_idle_path", None)
                if idle and idle != self.wav_file_name and os.path.isfile(idle):
                    try:
                        os.remove(idle)
                    except OSError:
                        pass
                self.blocks_selector_0.set_enabled(True)
                #self.blocks_selector_0.set_output_index(0)  #connect to wav file sink
                # Snapshot wall-clock + sink/source counters so we can compare
                # samples-written-to-WAV vs wall-clock at file close (see _1PPS_OFF
                # branch). Without this we have no way to spot capture-time skew
                # between the configured sample rate and what actually got written.
                self._wav_open_wall_t = time.time()
                self._wav_open_sink_n = self._wavsink_nitems_read()
                self._wav_open_src_n = self._src_nitems_written()
                _log.info("recording started: %s", self.wav_file_name)
                _log.info(
                    "recording start counters: wall=%.6f sink_nitems_read=%s src_nitems_written=%s",
                    float(self._wav_open_wall_t),
                    str(self._wav_open_sink_n),
                    str(self._wav_open_src_n),
                )
                _log.info(
                    "SNR probe: noise_floor=%s signal_bin=%s (snr=%s dB thresh=%s)",
                    noise_floor_level,
                    sig_level,
                    snr,
                    self.app_config["snr_threshold_db"],
                )
        else:
            if self.recording == 'Active' and time.time()-self.last_record_time > 0.5:  #0.5 second release time
                if self.gps_valid == True:
                    self.recording = '1PPS_ON'
                    self.pps_start_time = time.time()
                    self._pps_pulse_present = True
                    self.ser.write(self.turn_pps_on)
                    # Discard any GNRMC bytes that were *already in flight* when
                    # we wrote turn_pps_on. Without this, a GNRMC for the TOW
                    # *before* turn_pps_on can finish arriving on a later
                    # iteration, get parsed in the 1PPS_ON branch below, and be
                    # treated as the GNRMC anchor for our PPS cycle — anchoring
                    # us to a TOW where the first true TOW-aligned pulse never
                    # actually fires (PPS was off until after that TOW).
                    # The GNRMC transmission window (~80 ms / sec at 9600 baud)
                    # is ~8% of every second, so this race is not rare.
                    try:
                        self.ser.reset_input_buffer()
                    except Exception:
                        pass
                    self.serial_buffer = b''
                    _log.info("starting 1pps pulse (gps_valid=True)")
                else:
                    self.recording = '1PPS_OFF'
                    self.pulse_time = ''
                    self._pps_pulse_present = False
                    _log.warning(
                        "no valid GPS - skipping 1pps pulse "
                        "(rx_sidecar will record pps_pulse_present=False)"
                    )
            #elif self.recording == '1PPS_ON' and time.time() - self.pps_start_time > 1:
            elif self.recording == '1PPS_ON' and parsed_gnrmc:
                # Defense-in-depth against the "stale GNRMC" race described at
                # the turn_pps_on site: only accept a GNRMC whose embedded UTC
                # second is strictly *after* the wall-clock time at which we
                # wrote turn_pps_on. A GNRMC for an earlier TOW cannot describe
                # a pulse we ever produced (PPS was off at that TOW). This
                # check assumes wall-clock is NTP-synced to within < 1 s of
                # GPS time, which is also a precondition for the gnss_anchor
                # logic to be meaningful.
                if parsed_gnrmc != -1 and parsed_gnrmc <= self.pps_start_time:
                    _log.warning(
                        "rejecting stale GNRMC in 1PPS_ON: gnrmc=%s pps_on=%.3f "
                        "(GNRMC predates turn_pps_on; waiting for next sentence)",
                        parsed_gnrmc, float(self.pps_start_time),
                    )
                    return
                # 1 Hz alignToTow timing (relative to this branch firing):
                #   turn_pps_on was written at pps_start_time = T (mid-period,
                #     not TOW-aligned).
                #   The u-blox firmware, with alignToTow set, emits a 50-ish-ms
                #     "settling" pulse whose falling edge is locked to the next
                #     TOW boundary TOW_N + duty (= TOW_N + 0.1 s at 10% duty).
                #     Its rising edge is asynchronous to GPS time; this pulse
                #     is NOT a usable timing anchor.
                #   GNRMC for TOW_N starts streaming at TOW_N and finishes
                #     arriving ~80 ms later. parsed_gnrmc == TOW_N.
                #   The first *true* TOW-aligned pulse (the one we actually
                #     want as our anchor) fires at TOW_(N+1), i.e. one second
                #     AFTER parsed_gnrmc. Width = configured duty (100 ms).
                # Therefore anchor on parsed_gnrmc + 1, not parsed_gnrmc.
                self.pulse_time = parsed_gnrmc + 1
                # Sleep 1.5 s after GNRMC for TOW_N so the file ends ≈
                # TOW_(N+1) + 0.58 s:
                #   * the first true TOW-aligned pulse at TOW_(N+1) (rises at
                #     TOW_(N+1), falls at TOW_(N+1) + 0.1) is fully captured
                #     with ~0.48 s of post-pulse "mean" tail;
                #   * the settling pulse near TOW_N is in the file but
                #     ~1.1 s before file end, well outside find_pps_edge's
                #     0.7 s tail-search window;
                #   * the SECOND true TOW-aligned pulse at TOW_(N+2) would
                #     fire 0.42 s after file close and is excluded.
                # Lower bound for the sleep: uart_delay + 1.0 + duty +
                #     template_right_margin ≈ 0.08 + 1.0 + 0.10 + 0.15 = 1.33 s
                # Upper bound: 2.0 - uart_delay - tick_jitter ≈ 1.85 s
                # See "PPS / GPS Time-Pulse Anchoring" in
                # CLIENT_RECEIVER_PROCESSING_UPLOAD_ARCHITECTURE.md for the
                # full timeline and design constraints.
                time.sleep(1.5)
                self.ser.write(self.turn_pps_off)
                self.pps_off_cmd_time = time.time()
                _log.info(
                    "ending 1pps pulse; parsed_gnrmc=%s anchor=%s (= gnrmc+1)",
                    parsed_gnrmc,
                    getattr(self, "pulse_time", None),
                )
                self.recording = '1PPS_OFF'
            #elif self.recording == '1PPS_OFF' and time.time() - self.pps_start_time > 2:
            elif self.recording == '1PPS_OFF':
                _log.info("closing file %s", self.wav_file_name)
                _log.info(
                    "SNR probe at close: noise_floor=%s signal_bin=%s",
                    noise_floor_level,
                    sig_level,
                )
                self.blocks_selector_0.set_enabled(False)
                # Grab counters *after* selector disable so the sink count is
                # frozen and won't race with worker threads while we're closing.
                close_wall_t = time.time()
                sink_n_close = self._wavsink_nitems_read()
                src_n_close = self._src_nitems_written()
                self.blocks_wavfile_sink_0.close()
                fs = float(self.gui_samp_rate)
                if (
                    self._wav_open_wall_t is not None
                    and self._wav_open_sink_n is not None
                    and sink_n_close is not None
                    and fs > 0
                ):
                    samples = int(sink_n_close) - int(self._wav_open_sink_n)
                    dur_wall = float(close_wall_t) - float(self._wav_open_wall_t)
                    expected = dur_wall * fs
                    miss = expected - float(samples)
                    miss_ms = (miss / fs) * 1000.0
                    src_delta = (
                        int(src_n_close) - int(self._wav_open_src_n)
                        if (src_n_close is not None and self._wav_open_src_n is not None)
                        else None
                    )
                    src_msg = (
                        f" src_delta={src_delta}" if src_delta is not None else ""
                    )
                    if abs(miss_ms) > float(self._wd_warn_cum_ms):
                        _log.warning(
                            "recording closed: %s | wall_dur=%.6fs sink_samples=%d "
                            "expected=%.0f miss=%+.3f ms (effective rate=%.6f Hz)%s "
                            "[significant skew vs wall clock]",
                            self.wav_file_name, dur_wall, samples, expected,
                            miss_ms, samples / dur_wall if dur_wall > 0 else 0.0,
                            src_msg,
                        )
                    else:
                        _log.info(
                            "recording closed: %s | wall_dur=%.6fs sink_samples=%d "
                            "expected=%.0f miss=%+.3f ms (effective rate=%.6f Hz)%s",
                            self.wav_file_name, dur_wall, samples, expected,
                            miss_ms, samples / dur_wall if dur_wall > 0 else 0.0,
                            src_msg,
                        )
                self._wav_open_wall_t = None
                self._wav_open_sink_n = None
                self._wav_open_src_n = None
                self.recording = 'Idle'
                new_filename = self.wav_file_name.replace('.wav', '_' + str(self.pulse_time) + '.wav')
                os.rename(self.wav_file_name,new_filename)
                shutil.copy(self.app_config['dump1090_json_file'],new_filename.replace('.wav','.json'))
                # Demod / channelize need the *actual* LO at capture, not a blind config offset.
                rx_sidecar = os.path.splitext(new_filename)[0] + "_rx.json"
                _wav_stem = os.path.splitext(os.path.basename(new_filename))[0]
                _open_s, _gnss_s = stem_epochs_open_and_gnss(_wav_stem)
                # pps_pulse_present tells the processing stage whether a
                # TOW-aligned pulse is expected anywhere in this file. False
                # when the recorder skipped 1PPS_ON because gps_valid was
                # False at end-of-Active. process_recording.py uses this to
                # skip find_pps_edge entirely (no pulse to find) instead of
                # running the L1 detector on noise and producing a spurious
                # anchor.
                _pps_present = bool(getattr(self, "_pps_pulse_present", True))
                try:
                    with open(rx_sidecar, "w", encoding="utf-8") as f_rx:
                        json.dump(
                            {
                                "rx_lo_hz": float(self.center_freq),
                                "channel_freq_hz": float(self.app_config["freq"]) * 1e6,
                                "iq_sample_rate_hz": int(self.gui_samp_rate),
                                # Same epochs as WAV basename `<open_s>_<gnss_s>_...`
                                "recording_file_open_unix_s": _open_s,
                                "gnss_pulse_filename_anchor_unix_s": _gnss_s,
                                "pps_pulse_present": _pps_present,
                            },
                            f_rx,
                            indent=2,
                        )
                except OSError as e:
                    _log.error("could not write %s: %s", rx_sidecar, e)
                # process_recording.py builds 100 kHz I/Q WAV + demod audio; optional upload to
                # POST {upload.base_url}/v1/captures when config upload.enabled (multipart: metadata, iq, audio).
                _proc_env = os.environ.copy()
                _proc_env.setdefault(
                    "GUARDPOLICE_PROCESSING_LOG", "guardpolice_processing.log"
                )
                from gp_config import config_path

                _cfg = config_path()
                _proc_env["GUARDPOLICE_CONFIG"] = _cfg
                subprocess.Popen(
                    [
                        sys.executable,
                        os.path.join(_THIS_DIR, "process_recording.py"),
                        "-f",
                        new_filename,
                        "--config",
                        _cfg,
                    ],
                    env=_proc_env,
                )
                #subprocess.Popen(['python', 'demod_am_from_wav_already_xlated.py','--input-file',self.wav_file_name])
                #self.blocks_selector_0.set_output_index(1)  #connect to null sink

def main(top_block_cls=rtl_wavetrap, options=None):

    qapp = Qt.QApplication(sys.argv)

    tb = top_block_cls()

    tb.start()

    tb.show()

    def sig_handler(sig=None, frame=None):
        tb.stop()
        tb.wait()

        Qt.QApplication.quit()

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    timer = Qt.QTimer()
    timer.start(100)
    #timer.timeout.connect(lambda: None)
    timer.timeout.connect(lambda: tb.timer_function())

    qapp.exec_()

if __name__ == '__main__':
    from gp_logging import configure_logging
    from gp_config import add_config_argument, apply_config_arg

    configure_logging()
    _pre = ArgumentParser(add_help=False)
    add_config_argument(_pre)
    _pre_args, _ = _pre.parse_known_args()
    apply_config_arg(_pre_args)
    main()
