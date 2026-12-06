# prtouch support
#
# Copyright (C) 2018-2021  Creality <wangyulong878@sina.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import time
import socket
from . import probe
from . import bed_mesh as _bm_mod
from . import static_fit as _sfit
import math
import random
import threading
import datetime
import os
PR_VERSION = 307


# COMMANDS

# READ_PRES C=100
# TEST_SWAP
# DEAL_AVGS
# TRIG_TEST C=10
# SELF_CHECK_PRTOUCH
# START_STEP_PRTOUCH DIR=1 SPD=10 DIS=10
# NOZZLE_CLEAR HOT_MIN_TEMP=140 HOT_MAX_TEMP=260 BED_MAX_TEMP=100
# CHECK_BED_MESH AUTO_G29=1
# PRTOUCH_READY
# FORCE_MOVE STEPPER=stepper_x DISTANCE=5 VELOCITY=10
# PID_CALIBRATE HEATER=extruder TARGET=210
# PID_CALIBRATE HEATER=heater_bed TARGET=60
# SAFE_DOWN_Z DOWN_DIS=10 UP_DIS=5


PR_ERR_CODE_PRES_READ_DATA_TIMEOUT  = {'code':'key520', 'msg':'PR_ERR_CODE_PRES_READ_DATA_TIMEOUT: The data read interval is too large, need=11ms, actual={0}.', 'values':[]}
PR_ERR_CODE_PRES_VAL_IS_CONSTANT    = {'code':'key521', 'msg':'PR_ERR_CODE_PRES_VAL_IS_CONSTANT: The pressure data for channel={0} is incorrect. The value is constant {1}.', 'values':[]}
PR_ERR_CODE_PRES_NOT_BE_SENSED      = {'code':'key522', 'msg':'PR_ERR_CODE_PRES_NOT_BE_SENSED: The pressure data in channel={0} cannot be properly sensed.', 'values':[]}
PR_ERR_CODE_PRES_LOST_RUN_DATA      = {'code':'key523', 'msg':'PR_ERR_CODE_PRES_LOST_RUN_DATA: The pressure data is lost when the probe is over and waiting for the data to be sent back.', 'values':[]}
PR_ERR_CODE_PRES_NOISE_TOO_BIG      = {'code':'key524', 'msg':'PR_ERR_CODE_PRES_NOISE_TOO_BIG: Sensor data noise is too big, channel={0}.', 'values':[]}
PR_ERR_CODE_PRESS_TOO_LARGE         = {'code':'key525', 'msg':'PR_ERR_CODE_PRESS_TOO_LARGE: Excessive pressure was detected, possibly from the nozzle scraping the hot bed, channel={0}.', 'values':[]} 
PR_ERR_CODE_HAVE_LOST_STEP          = {'code':'key526', 'msg':'PR_ERR_CODE_HAVE_LOST_STEP: Z-axis motor step loss was found.', 'values':[]}
PR_ERR_CODE_STEP_LOST_RUN_DATA      = {'code':'key527', 'msg':'PR_ERR_CODE_STEP_LOST_RUN_DATA: The motor step data is lost when the probe is over and waiting for data return', 'values':[]}
PR_ERR_CODE_FATESTART_TO_LOW        = {'code':'key528', 'msg':'PR_ERR_CODE_FATESTART_TO_LOW: [bed_mesh] -> Fate_start is too small and must be greater than 0..', 'values':[]}
PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT = {'code':'key529', 'msg':'PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT: G28 Z try probe out of times.', 'values':[]}
PR_ERR_CODE_G28_Z_DETECTION_ERROR   = {'code':'key530', 'msg':'PR_ERR_CODE_G28_Z_DETECTION_ERROR: G28 Z probe ERROR.', 'values':[]}
PR_ERR_CODE_G29_Z_DETECTION_TIMEOUT = {'code':'key531', 'msg':'PR_ERR_CODE_G29_Z_DETECTION_TIMEOUT: G29 Z probe timed out.', 'values':[]}
PR_ERR_CODE_SWAP_PIN_DETECTI        = {'code':'key532', 'msg':'PR_ERR_CODE_SWAP_PIN_DETECTI: The synchronization pin test failed, pres_swap_pin={0}, step_swap_pin={1}.', 'values':[]} 
PR_ERR_CODE_CK_BED_MESH_OUT_RANGE   = {'code':'key533', 'msg':'PR_ERR_CODE_CK_BED_MESH_OUT_RANGE: A hot bed tilting procedure that differs too much from bed_mesh data.', 'values':[]}
PR_ERR_CODE_CAL_DATA_ERROR          = {'code':'key534', 'msg':'PR_ERR_CODE_CAL_DATA_ERROR: An error occurred during data calculation..', 'values':[]}
PR_ERR_CODE_CAL_ERR_POINT           = {'code':'key535', 'msg':'PR_ERR_CODE_CAL_ERR_POINT: Multiple abnormal measurement points occur and cannot be corrected by measurement.', 'values':[]}   

MAX_PRES_CNT = 4
MAX_STEP_CNT = 4
MAX_BUF_LEN = 32


# PRTouch "endstop" wrapper
class _StaticConstHeaterCtl:
    # Ersetzt waehrend der Messung die PID-Regelung: konstante Heizleistung, kein Nachregeln.
    def __init__(self, heater, duty):
        self.heater = heater
        self.duty = duty
    def temperature_update(self, read_time, temp, target_temp):
        self.heater.set_pwm(read_time, self.duty)
    def check_busy(self, eventtime, smoothed_temp, target_temp):
        return False

class PRTouchEndstopWrapper:
    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.steppers = []
        self.dbg_msg = {}
        self.shut_down = False
        self.run_step_prtouch_flag = False
        self.jump_probe_ready, self.has_save_sys_acc = False, False
        self.safe_move_z_tri_call_back, self.safe_move_z_all_cnt = None, 0
        self.mm_per_step, self.pres_tri_time, self.step_tri_time, self.pres_tri_chs, self.pres_buf_cnt = 0, 0, 0, 0, 0
        self.rdy_pos, self.gap_pos = None, None
        self.ovr_det_hold, self.mm_per_step = 0, None
        self.ver_step, self.ver_pres, self.ver_prth = 'V0.0', 'V0.0', ('V' + str(PR_VERSION / 100))
        self.sys_max_velocity, self.sys_max_accel, self.sys_max_z_velocity, self.sys_max_z_accel = 0, 0, 0, 0

        self.step_res, self.pres_res, self.steppers = [], [], []
        self.read_swap_prtouch_cmd, self.start_step_prtouch_cmd = None, None
        self.write_swap_prtouch_cmd, self.read_pres_prtouch_cmd, self.start_pres_prtouch_cmd = None, None, None
        self.bed_mesh, self.toolhead, self.bed_mesh, self.pheaters, self.heater_hot, self.heater_bed = None, None, None, None, None, None
        # 0. Base Cfg
        self.use_adc            = config.getboolean('use_adc', default=False)
        # 1. Tri Cfg
        self.tri_acq_ms         = config.getint('tri_acq_ms', default=(1 if self.use_adc else 12), minval=1, maxval=1000) 
        self.tri_send_ms        = config.getint('tri_send_ms', default=10, minval=1, maxval=1000) 
        self.tri_need_cnt       = config.getint('tri_need_cnt', default=1, minval=1, maxval=MAX_PRES_CNT) 
        self.tri_hftr_cut       = config.getfloat('tri_hftr_cut', default=2, minval=0.01, maxval=100.)
        self.cal_hftr_cut       = config.getfloat('cal_hftr_cut', default=10, minval=0.01, maxval=100.)        
        self.tri_lftr_k1        = config.getfloat('tri_lftr_k1', default=(0.50 if self.use_adc else 0.70), minval=0., maxval=1.)
        self.cal_lftr_k1        = config.getfloat('cal_lftr_k1', default=(0.65 if self.use_adc else 0.85), minval=0., maxval=1.)         
        self.tri_min_hold       = config.getint('tri_min_hold', default=(3 if self.use_adc else 2000), minval=1, maxval=200000)
        self.tri_max_hold       = config.getint('tri_max_hold', default=(3072 if self.use_adc else 6000), minval=self.tri_min_hold, maxval=600000)
        self.tri_min_hold_init  = self.tri_min_hold
        self.tri_max_hold_init  = self.tri_max_hold

        # 2. Debug Cfg
        self.show_msg           = config.getboolean('show_msg', default=False)
        self.tri_wave_ip        = config.get('tri_wave_ip', None)        
        # 3. Shake Z Cfg
        self.shake_cnt          = config.getint('shake_cnt', default=2, minval=1, maxval=512)
        self.shake_range        = config.getint('shake_range', default=0.5, minval=0.1, maxval=2)
        # 4. Clear Nozzle Cfg
        self.hot_min_temp       = config.getfloat('hot_min_temp', default=180, minval=80, maxval=200)
        self.hot_max_temp       = config.getfloat('hot_max_temp', default=200, minval=180, maxval=300)
        self.bed_max_temp       = config.getfloat('bed_max_temp', default=45, minval=45, maxval=130)
        self.bed_temp           = config.getfloat('bed_temp', default=45, minval=45, maxval=130)
        self.pa_clr_dis_mm      = config.getfloat('pa_clr_dis_mm', default=30, minval=2, maxval=100)
        self.pa_clr_down_mm     = config.getfloat('pa_clr_down_mm', default=-0.15, minval=-1, maxval=1)
        self.clr_noz_start_x    = config.getfloat('clr_noz_start_x', default=0, minval=-1, maxval=1000)
        self.clr_noz_start_y    = config.getfloat('clr_noz_start_y', default=0, minval=0, maxval=1000)
        self.clr_noz_len_x      = config.getfloat('clr_noz_len_x', default=0, minval=0, maxval=1000)
        self.clr_noz_len_y      = config.getfloat('clr_noz_len_y', default=0, minval=0, maxval=1000)    
        self.clr_xy_spd         = config.getfloat('clr_xy_spd', default=2.0, minval=0.1, maxval=10)
        ###quick clear nozzle
        self.clr_noz_quick      = config.getboolean('clr_noz_quick', default=False)
        self.clr_quick_times    = config.getint('clr_quick_times', default=5, minval=1, maxval=10) 
        self.clr_quick_high     = config.getfloat('clr_quick_high', default=2.0, minval=0.1, maxval=10) 
        self.clr_xy_quick_spd   = config.getfloat('clr_xy_quick_spd', default=100.0, minval=10.0, maxval=300.0) 
        self.clr_quick_react_dis = config.getfloat('clr_quick_react_dis', default=5.0, minval=0.0, maxval=15.0) 

        # 5. Speed Cfg
        self.tri_z_down_spd     = config.getfloat('speed', default=(10 if self.use_adc else 2.5), minval=0.1, maxval=(30 if self.use_adc else 5)) # speed
        self.tri_z_fine_spd     = config.getfloat('fine_speed', default=self.tri_z_down_spd, minval=0.1, maxval=(30 if self.use_adc else 5)) # fine/precision descent speed
        self.tri_z_up_spd       = config.getfloat('lift_speed', self.tri_z_down_spd * (1.0 if self.use_adc else 2.0), minval=0.1, maxval=100)
        self.rdy_xy_spd         = config.getfloat('rdy_xy_spd', default=(300 if self.use_adc else 200), minval=1, maxval=1000)
        self.rdy_z_spd          = config.getfloat('rdy_z_spd', default=self.tri_z_up_spd, minval=1, maxval=50)
        self.acc_ctl_mm         = config.getfloat('acc_ctl_mm', (0.5 if self.use_adc else 0.25), minval=0, maxval=10)
        self.low_spd_nul        = config.getint('low_spd_nul', 5, minval=1, maxval=10)
        self.send_step_duty     = config.getint('send_step_duty', 16, minval=0, maxval=10)
        self.run_max_velocity   = config.getfloat('run_max_velocity', default=500, minval=1, maxval=5000)
        self.run_max_accel      = config.getfloat('run_max_accel', default=500, minval=1, maxval=50000)  
        self.run_max_z_velocity = config.getfloat('run_max_z_velocity', default=20, minval=1, maxval=5000)
        self.run_max_z_accel    = config.getfloat('run_max_z_accel', default=200, minval=1, maxval=50000) 
        # 6. Gap Cfg
        self.z_gap_spd          = config.getfloat('z_gap_spd', default=(2 if self.use_adc else 0.6), minval=0, maxval=1)
        self.need_measure_gap   = config.getboolean('need_measure_gap', default=False) 
        self.gap_dis_range      = config.getfloat('gap_dis_range', default=0.6, minval=0.2, maxval=2)
        self.check_bed_mesh_max_err = config.getfloat('check_bed_mesh_max_err', default=0.2, minval=0.01, maxval=1)
        self.stored_profs       = config.get_prefix_sections('prtouch')
        self.stored_profs       = self.stored_profs[1] if len(self.stored_profs) == 2 else None
        # 6. Other Cfg
        self.need_self_check    = config.getboolean('need_self_check', default=False) 
        self.bed_max_err        = config.getfloat('bed_max_err', (5 if self.use_adc else 3), minval=1, maxval=10)  
        self.max_z              = config.getsection('stepper_z').getfloat('position_max', default=300, minval=10, maxval=500)
        self.min_z              = config.getsection('stepper_z').getfloat('position_min', default=-10, minval=-20, maxval=100)
        self.g29_down_min_z     = config.getfloat('g29_down_min_z', default=25, minval=5, maxval=500)
        self.probe_min_3err     = config.getfloat('probe_min_3err', default=0.1, minval=0.01, maxval=1)
        # --- Statische Kontaktbestimmung (Stillstands-Messung) ---
        self.static_probe       = config.getboolean('static_probe', default=False)
        self.static_pre_mm      = config.getfloat('static_pre_mm', default=0.10, minval=0.02, maxval=0.5)
        self.static_post_mm     = config.getfloat('static_post_mm', default=0.10, minval=0.02, maxval=0.5)
        self.static_step_mm     = config.getfloat('static_step_mm', default=0.005, minval=0.0012, maxval=0.05)
        self.static_avg_cnt     = config.getint('static_avg_cnt', default=4, minval=1, maxval=32)
        self.static_settle_ms   = config.getint('static_settle_ms', default=50, minval=0, maxval=1000)
        self.static_contact_cnt = config.getint('static_contact_cnt', default=3000, minval=100, maxval=200000)
        self.static_force_limit = config.getint('static_force_limit', default=30000, minval=1000, maxval=400000)
        self.static_need_pts    = config.getint('static_need_pts', default=5, minval=3, maxval=30)
        self.static_speed       = config.getfloat('static_speed', default=1.0, minval=0.1, maxval=5)
        self.static_max_dev     = config.getfloat('static_max_dev', default=0.15, minval=0.02, maxval=1)
        self.static_min_slope   = config.getfloat('static_min_slope', default=250., minval=0., maxval=5000.)
        self.static_agree_tol   = config.getfloat('static_agree_tol', default=0.010, minval=0.001, maxval=0.1)
        self.static_heater_off  = config.getboolean('static_heater_off', default=True)
        self.static_heater_off_ms = config.getint('static_heater_off_ms', default=15000, minval=0, maxval=60000)
        self.static_win_up      = config.getfloat('static_win_up', default=0.8, minval=0., maxval=5.)
        self.static_win_timeout = config.getfloat('static_win_timeout', default=120., minval=10., maxval=600.)
        self.static_win_meas    = config.getfloat('static_win_meas', default=0.5, minval=-2., maxval=5.)
        self.static_win_boost   = config.getfloat('static_win_boost', default=5.0, minval=0., maxval=20.)
        self._static_no_window  = False
        self.static_bed_hold    = config.getboolean('static_bed_hold', default=False)
        self.static_bed_hold_ms = config.getint('static_bed_hold_ms', default=1000, minval=0, maxval=30000)
        self._bed_hold_old_ctl  = None
        self.static_pwm_tau_s   = config.getfloat('static_pwm_tau_s', default=45., minval=5., maxval=600.)
        self._static_pwm_ema    = None
        config.get_printer().register_event_handler('klippy:ready', self._static_ema_ready)
        self.static_coarse_speed = config.getfloat('static_coarse_speed', default=0.5, minval=0.1, maxval=5)
        self.step_base          = config.getint('step_base', 1, minval=1, maxval=10) 
        self.g28_wait_cool_down = config.getboolean('g28_wait_cool_down', default=False)
        self.best_above_z       = config.getfloat('best_above_z', default=(3 if self.use_adc else 2), minval=0.5, maxval=10) # above (minval von 2 auf 0.5 gesenkt)
        self.safe_z_dead_dis    = config.getfloat('safe_z_dead_dis', default=2, minval=0, maxval=10)
        # 7. Fan Cfg
        self.fan_heat_min_spd   = config.getfloat('fan_heat_min_spd', default=0.3, minval=0, maxval=255) 
        self.fan_heat_max_spd   = config.getfloat('fan_heat_max_spd', default=1.0, minval=0, maxval=255)

        self.gcode              = self.printer.lookup_object('gcode')
        self.lost_step_dis      = config.getfloat('lost_step_dis', default=0.5, minval=0, maxval=10)
        self.tilt_corr_dis      = config.getfloat('tilt_corr_dis', default=0, minval=-0.1, maxval=0.1)
        self.auto_reg29_after_lost_step = config.getboolean('auto_reg29_after_lost_step', default=True)

        self.noz_ex_com         = config.getfloat('noz_ex_com', default=0.0, minval=0, maxval=1)    # Nozzle expansion compensation
        self.sys_time_duty      = config.getfloat('sys_time_duty', default=0.001, minval=0.00001, maxval=0.010)
        self.is_corexz          = str(config.getsection('printer').get('kinematics')) == 'corexz'
        # 1. Load Swap Pins
        self.step_swap_pin = config.get('step_swap_pin')
        self.pres_swap_pin = config.get('pres_swap_pin')
        # 1. Load Pres Pins
        self.pres_cnt = config.getint('pres_cnt', 1, 1, MAX_PRES_CNT) 
        self.pres_clk_pins, self.pres_sdo_pins, self.pres_adc_pins = [], [], []
        for i in range(self.pres_cnt):
            if self.use_adc:
                self.pres_adc_pins.append(config.get('pres%d_adc_pins' % i))
            else:
                self.pres_clk_pins.append(config.get('pres%d_clk_pins' % i))
                self.pres_sdo_pins.append(config.get('pres%d_sdo_pins' % i))
        # 2. Load Step Pins
        self.z_step_pins, self.z_dir_pins = [], []
        for s in ['stepper_z', 'stepper_x' if self.is_corexz else 'stepper_z1', 'stepper_z2', 'stepper_z3']:
            if config.has_section(s):
                sec = config.getsection(s)
                self.z_step_pins.append(sec.get('step_pin'))
                self.z_dir_pins.append(sec.get('dir_pin'))
            pass
        # 3. Creat Step And Pres Oid
        self.ppins = self.printer.lookup_object('pins')    
        self.step_mcu, self.pres_mcu = self.ppins.chips['mcu'], self.ppins.chips['mcu']
        if self.step_swap_pin and self.pres_swap_pin:
            self.step_mcu = self.ppins.parse_pin(self.step_swap_pin, True, True)['chip']
            self.pres_mcu = self.ppins.parse_pin(self.pres_swap_pin, True, True)['chip']
        self.step_oid, self.pres_oid = self.step_mcu.create_oid(), self.pres_mcu.create_oid()

        self.step_mcu.register_config_callback(self._build_step_config)
        self.pres_mcu.register_config_callback(self._build_pres_config)

        self.gcode.register_command('TEST_PRTH', self.cmd_TEST_PRTH, desc=self.cmd_TEST_PRTH_help)
        self.gcode.register_command('READ_PRES', self.cmd_READ_PRES, desc=self.cmd_READ_PRES_help)
        self.gcode.register_command('TEST_SWAP', self.cmd_TEST_SWAP, desc=self.cmd_TEST_SWAP_help)
        self.gcode.register_command('DEAL_AVGS', self.cmd_DEAL_AVGS, desc=self.cmd_DEAL_AVGS_help)
        self.gcode.register_command('STATIC_HOME_Z', self.cmd_STATIC_HOME_Z, desc='Z-Homing: grob (alte Methode) + exakte Messung in der Mitte')
        self.gcode.register_command('STATIC_HOME', self.cmd_STATIC_HOME, desc='Homing: grob (alte Methode) + exakte Messung in der Mitte, Nullpunkt setzen')
        self.gcode.register_command('STATIC_MESH2', self.cmd_STATIC_MESH2, desc='Mesh: pro Punkt aufheizen, abschalten, bei Solltemperatur fallend messen')
        self.gcode.register_command('PRTOUCH_SET', self.cmd_PRTOUCH_SET, desc='Laufzeit: SPEED=<mm/s> STATIC=<0|1>')
        self.gcode.register_command('STATIC_MESH', self.cmd_STATIC_MESH, desc='Mesh per Stillstands-Messung in Abkuehlfenstern mit Referenzpunkt')
        self.gcode.register_command('STATIC_MESH_AVG', self.cmd_STATIC_MESH_AVG, desc='Mesh-Profile mitteln: PROFILES=a,b PROFILE=ziel ADD=<mm> REMOVE=1')
        self.gcode.register_command('STATIC_BED_HOLD', self.cmd_STATIC_BED_HOLD, desc='Bettheizung auf konstante Leistung einfrieren (S=1) / Regelung wiederherstellen (S=0)')
        self.gcode.register_command('TRIG_TEST', self.cmd_TRIG_TEST, desc=self.cmd_TRIG_TEST_help)    
        self.gcode.register_command('CHECK_BED_MESH', self.cmd_CHECK_BED_MESH, desc=self.cmd_CHECK_BED_MESH_help)
        self.gcode.register_command('PRTOUCH_READY', self.cmd_PRTOUCH_READY, desc=self.cmd_PRTOUCH_READY_help)     
        self.gcode.register_command('NOZZLE_CLEAR', self.cmd_NOZZLE_CLEAR, desc=self.cmd_NOZZLE_CLEAR_help)       
        self.gcode.register_command('SAFE_DOWN_Z', self.cmd_SAFE_DOWN_Z, desc=self.cmd_SAFE_DOWN_Z_help)   
        self.gcode.register_command('SAFE_MOVE_Z', self.cmd_SAFE_MOVE_Z, desc=self.cmd_SAFE_MOVE_Z_help)    
        self.gcode.register_command('COARSE_HOME_Z', self.cmd_COARSE_HOME_Z, desc=self.cmd_COARSE_HOME_Z_help) 
        self.gcode.register_command('SELF_CHECK_PRTOUCH', self.cmd_SELF_CHECK_PRTOUCH, desc=self.cmd_SELF_CHECK_PRTOUCH_help)
        self.gcode.register_command('START_STEP_PRTOUCH', self.cmd_START_STEP_PRTOUCH, desc=self.cmd_START_STEP_PRTOUCH_help)

        self.step_mcu.register_response(self._handle_step_debug_prtouch, "debug_prtouch", self.step_oid)
        self.step_mcu.register_response(self._handle_result_run_step_prtouch, "result_run_step_prtouch", self.step_oid)
        
        self.pres_mcu.register_response(self._handle_pres_debug_prtouch, "debug_prtouch", self.pres_oid)
        self.pres_mcu.register_response(self._handle_result_run_pres_prtouch, "result_run_pres_prtouch", self.pres_oid)
        self.pres_mcu.register_response(self._handle_result_read_pres_prtouch, "result_read_pres_prtouch", self.pres_oid)

        self.v_sd = self.printer.lookup_object('virtual_sdcard', None)
        self.run_sta_status = 1
        self.z_set_status = False
        self.nozzle_clear_z_out_of_range = False
        self.After_G28Z_skip_bed_tilt_flag = False
        self.trig_info = [-1,-1,-1,-1]
        self.Tri_bed_test_z = []
        self.save_pres_file = None
        pass

    def _build_step_config(self):
        self.bed_mesh   = self.printer.lookup_object('bed_mesh')
        self.toolhead   = self.printer.lookup_object("toolhead")
        self.probe      = self.printer.lookup_object("probe")
        self.pheaters   = self.printer.lookup_object('heaters')
        self.heater_hot = self.printer.lookup_object('extruder').heater
        self.heater_bed = self.printer.lookup_object('heater_bed').heater

        if 'heater_fan' in self.printer.objects:
            self.fan_heat_obj = self.printer.lookup_object('heater_fan')
        if 'fan' in self.printer.objects:
            self.fan_mode_obj = self.printer.lookup_object('fan')

        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max
        ###yinzhi
        #if self.clr_noz_start_x <= 0 or self.clr_noz_start_y <= 0 or self.clr_noz_len_x <= 0 or self.clr_noz_len_y <= 0:
        #    self.clr_noz_start_x = (max_x - min_x) * 1 / 3 + min_x
        #    self.clr_noz_start_y = max_y - 6
        #    self.clr_noz_len_x = (max_x - min_x) * 1 / 3
        #    self.clr_noz_len_y = 5

        random.seed(time.time()) 
        self.rdy_pos = [[min_x, min_y, self.bed_max_err], [min_x, max_y, self.bed_max_err],
                        [max_x, max_y, self.bed_max_err], [max_x, min_y, self.bed_max_err]]
        self.gap_pos = [[min_x, min_y, 0 if (not self.stored_profs or not self.need_measure_gap) else self.stored_profs.getfloat('z_gap_00', default=0, minval=0, maxval=1)],
                        [min_x, max_y, 0 if (not self.stored_profs or not self.need_measure_gap) else self.stored_profs.getfloat('z_gap_01', default=0, minval=0, maxval=1)],
                        [max_x, max_y, 0 if (not self.stored_profs or not self.need_measure_gap) else self.stored_profs.getfloat('z_gap_11', default=0, minval=0, maxval=1)],
                        [max_x, min_y, 0 if (not self.stored_profs or not self.need_measure_gap) else self.stored_profs.getfloat('z_gap_10', default=0, minval=0, maxval=1)]]
        
        self.step_mcu.add_config_cmd('config_step_prtouch oid=%d step_cnt=%d swap_pin=%s sys_time_duty=%u' 
                                     % (self.step_oid, len(self.z_step_pins), self.ppins.parse_pin(self.step_swap_pin, True, True)['pin'], int(self.sys_time_duty * 100000)))

        for i in range(len(self.z_step_pins)):
            step_par = self.ppins.parse_pin(self.z_step_pins[i], True, True)
            dir_par = self.ppins.parse_pin(self.z_dir_pins[i], True, True)
            if self.is_corexz:
                if i == 0:
                    self.step_mcu.add_config_cmd('add_step_prtouch oid=%d index=%d dir_pin=%s step_pin=%s dir_invert=%d step_invert=%d' % (self.step_oid, i, dir_par['pin'], step_par['pin'], not dir_par['invert'], step_par['invert']))
                else:
                    self.step_mcu.add_config_cmd('add_step_prtouch oid=%d index=%d dir_pin=%s step_pin=%s dir_invert=%d step_invert=%d' % (self.step_oid, i, dir_par['pin'], step_par['pin'], dir_par['invert'], step_par['invert']))
            else:
                self.step_mcu.add_config_cmd('add_step_prtouch oid=%d index=%d dir_pin=%s step_pin=%s dir_invert=%d step_invert=%d' % (self.step_oid, i, dir_par['pin'], step_par['pin'], dir_par['invert'], step_par['invert']))
            
        self.read_swap_prtouch_cmd = self.step_mcu.lookup_query_command('read_swap_prtouch oid=%c', 'result_read_swap_prtouch oid=%c sta=%c', oid=self.step_oid)
        self.start_step_prtouch_cmd = self.step_mcu.lookup_command('start_step_prtouch oid=%c dir=%c send_ms=%c step_cnt=%u step_us=%u acc_ctl_cnt=%u low_spd_nul=%c send_step_duty=%c auto_rtn=%c', cq=None)
        self.manual_get_steps_cmd = self.step_mcu.lookup_query_command('manual_get_steps oid=%c index=%c', 'result_manual_get_steps oid=%c index=%c tri_time=%u tick0=%u tick1=%u tick2=%u tick3=%u step0=%u step1=%u step2=%u step3=%u', oid=self.step_oid)
        pass

    def _build_pres_config(self):
        self.pres_mcu.add_config_cmd('config_pres_prtouch oid=%d use_adc=%d pres_cnt=%d swap_pin=%s sys_time_duty=%u' 
                                     % (self.pres_oid, self.use_adc, self.pres_cnt, self.ppins.parse_pin(self.pres_swap_pin, True, True)['pin'], int(self.sys_time_duty * 100000)))
        for i in range(self.pres_cnt):
            if self.use_adc:
                adc_par = self.ppins.parse_pin(self.pres_adc_pins[i], True, True)
                self.pres_mcu.add_config_cmd('add_pres_prtouch oid=%d index=%d clk_pin=%s sda_pin=%s' % (self.pres_oid, i, adc_par['pin'], adc_par['pin']))
            else:
                clk_par = self.ppins.parse_pin(self.pres_clk_pins[i], True, True)
                sdo_par = self.ppins.parse_pin(self.pres_sdo_pins[i], True, True)
                self.pres_mcu.add_config_cmd('add_pres_prtouch oid=%d index=%d clk_pin=%s sda_pin=%s' % (self.pres_oid, i, clk_par['pin'], sdo_par['pin']))
   
        self.write_swap_prtouch_cmd = self.pres_mcu.lookup_query_command('write_swap_prtouch oid=%c sta=%c', 'resault_write_swap_prtouch oid=%c', oid=self.pres_oid)
        self.read_pres_prtouch_cmd = self.pres_mcu.lookup_command('read_pres_prtouch oid=%c acq_ms=%u cnt=%u', cq=None)
        self.start_pres_prtouch_cmd = self.pres_mcu.lookup_command('start_pres_prtouch oid=%c tri_dir=%c acq_ms=%c send_ms=%c need_cnt=%c tri_hftr_cut=%u tri_lftr_k1=%u min_hold=%u max_hold=%u', cq=None)
        self.deal_avgs_prtouch_cmd = self.pres_mcu.lookup_query_command('deal_avgs_prtouch oid=%c base_cnt=%c', 'result_deal_avgs_prtouch oid=%c ch0=%i ch1=%i ch2=%i ch3=%i', oid=self.pres_oid)
        
        self.manual_get_pres_cmd = self.pres_mcu.lookup_query_command('manual_get_pres oid=%c index=%c', 'resault_manual_get_pres oid=%c index=%c tri_time=%u tri_chs=%c buf_cnt=%u tick_0=%u ch0_0=%i ch1_0=%i ch2_0=%i ch3_0=%i tick_1=%u ch0_1=%i ch1_1=%i ch2_1=%i ch3_1=%i', oid=self.pres_oid)
        pass
    
    #region Handles
    def _handle_step_debug_prtouch(self, params):
        # self.print_msg('HD_STEP_DEBUG', str(params))
        self.ver_step = 'V' + str(params['version'] / 100)
        pass

    def _handle_result_run_step_prtouch(self, params):
        # self.print_msg('HD_RUN_STEP', str(params))
        self.step_tri_time = params['tri_time'] / 10000.
        for i in range(4):
            sdir = {'tick': params['tick%d' % i] / 10000., 'step': params['step%d' % i], 'index': params['index']}
            self.step_res.append(sdir)
        if self.safe_move_z_tri_call_back != None and len(self.step_res) == MAX_BUF_LEN:
            run_dis = (self.safe_move_z_all_cnt - self.step_res[-1]['step']) * self.mm_per_step
            self.safe_move_z_tri_call_back(run_dis)
            self.safe_move_z_tri_call_back = None
            self.print_msg('SAFE_MOVE_Z', 'tri_dis = %f' % run_dis, True)
        pass
    
    def _handle_pres_debug_prtouch(self, params):
        # self.print_msg('HD_PRES_DEBUG', str(params))
        self.ver_pres = 'V' + str(params['version'] / 100)
        pass

    def _handle_result_run_pres_prtouch(self, params):
        # self.print_msg('HD_RUN_PRES', str(params))
        self.pres_tri_time = params['tri_time'] / 10000.
        self.pres_tri_chs = params['tri_chs']
        self.pres_buf_cnt = params['buf_cnt']
        for i in range(2):
            rdir = {'tick':params['tick_%d' % i] / 10000., 'ch0':params['ch0_%d' % i], 'ch1':params['ch1_%d' % i], 'ch2':params['ch2_%d' % i], 'ch3':params['ch3_%d' % i], 'index': params['index']}
            self.pres_res.append(rdir)
        pass 

    def _handle_result_read_pres_prtouch(self, params):
        # self.print_msg('HD_READ_PRES', str(params), True)
        self.pres_res.append(params)
        pass
    #endregion

    #region System
    def get_mcu(self):
        return self.step_mcu
    
    def get_position_endstop(self):
        return 0
    
    def add_stepper(self, stepper):
        if not hasattr(self, 'steppers') or self.steppers is None:
            self.steppers = []
        if stepper not in self.steppers:
            self.steppers.append(stepper)
        try:
            if len(self.steppers) > 0:
                self.mm_per_step = self.steppers[0].get_step_dist() * self.step_base
        except Exception:
            pass

    def get_steppers(self):
        return list(self.steppers)

    def home_start(self, print_time, sample_time, sample_count, rest_time, triggered=True):
        return True

    def home_wait(self, home_end_time):
        return True
    
    def multi_probe_begin(self):
        pass

    def multi_probe_end(self):
        pass

    def query_endstop(self, print_time):
        return False
    
    def probe_prepare(self, hmove):
        pass

    def probe_finish(self, hmove):
        pass
    #endregion

    #region Prtouch
    def print_msg(self, title, msg, force=False):
        logging.info('[%s] %s' , title, msg)
        if not self.show_msg and not force:
            return
        if title != 'SHOW_WAVE':
            self.gcode.respond_info('[' + title + ']' + msg)
        if self.tri_wave_ip is None:
            return
        if title not in self.dbg_msg:   
            self.dbg_msg[title] = len(self.dbg_msg)
        ss = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        ss.sendto((str(self.dbg_msg[title]) + '$' + title + '$' + time.strftime("%H:%M:%S ")  + '$' +  msg + '\n').encode(), (str(self.tri_wave_ip), 21021))
        ss.close() 
        pass

    def print_ary(self, title, ary, lent=32, pt_cnt=2, force=False):
        st = '['
        for i in range(len(ary) - lent, len(ary)):
            st = st + ("%." + ("%df, " % pt_cnt)) % (ary[i])      
        st += ']'      
        logging.info('[%s] %s' , title, st)
        if self.show_msg or force:
            self.print_msg(title, st, force)
        pass

    def print_res(self, title='None'):
        t_buf, p_buf = [], []
        for i in range(len(self.step_res)):
            t_buf.append(self.step_res[i]['tick'])
            p_buf.append(self.step_res[i]['step'])   
        self.print_ary('STEP_TICK', t_buf, len(t_buf))
        self.print_ary('STEP_DATA', p_buf, len(p_buf))

        t_buf, p_buf = [], [[], [], [], []]
        for i in range(len(self.pres_res)):
            t_buf.append(self.pres_res[i]['tick'])
            for j in range(self.pres_cnt):
                p_buf[j].append(self.pres_res[i]['ch%d' % j])

        self.print_ary('PRES_TICK', t_buf, len(t_buf))
        for i in range(self.pres_cnt):
            self.send_wave_tri(i, p_buf[i])
            self.print_ary('PRES_CH%d' % i, p_buf[i], len(p_buf[i]))
            pass
        pass

    def ck_and_raise_error(self, ck, err_code, vals=[]):  
        if not ck:
            return
        self.enable_steps()
        now_pos = self.toolhead.get_position()
        step_cnt, step_us, acc_ctl_cnt = self.get_step_cnts(self.g29_down_min_z, self.tri_z_down_spd)
        self.start_step_prtouch_cmd.send([self.step_oid, 1, self.tri_send_ms, step_cnt, step_us, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
        t_last = time.time()
        while (time.time() - t_last < 20) and (len(self.step_res) != MAX_BUF_LEN):
            self.delay_s(0.010)
        self.start_step_prtouch_cmd.send([self.step_oid, 0, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
        self.toolhead.set_position(now_pos[:2] + [0, now_pos[3]], homing_axes=[2])
      
        self.disable_steps()
        err_code['values'] = vals
        self.print_msg('RAISE_ERROR', str(err_code), True)
        err_code['msg'] = 'Shutdown due to ' + err_code['msg']
        self.printer.invoke_shutdown(str(err_code))
        # while True:
        #     self.delay_s(1.)
        #     self.print_msg('RAISE_ERROR', str(err_code), True)
        raise self.printer.command_error(str(err_code))

    def send_wave_tri(self, ch, ary):
        msg = '%d' % ch
        for i in range(len(ary)):
            msg += ',%d' % ary[i]
        self.print_msg('SHOW_WAVE', msg)
        pass

    def delay_s(self, delay_s):
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        if not self.printer.is_shutdown():
            self.toolhead.get_last_move_time()
            eventtime = reactor.pause(eventtime + delay_s)
            pass

    def get_linear2(self, p1, p2, po, is_base_x):
        if (math.fabs(p1[0] - p2[0]) < 0.001 and is_base_x) or (math.fabs(p1[1] - p2[1]) < 0.001 and not is_base_x):
            return po
        a = (p2[2] - p1[2]) / ((p2[0] - p1[0]) if is_base_x else (p2[1] - p1[1]))
        b = p1[2] - (p1[0] if is_base_x else p1[1]) * a
        po[2] = a * (po[0] if is_base_x else po[1]) + b
        return po

    def ck_g28ed(self):
        for i in range(3):
            if self.toolhead.kin.limits[i][0] > self.toolhead.kin.limits[i][1]:
                self.gcode.run_script_from_command('G28')
                break
        pass

    def set_step_par(self, load_sys=True):
        if load_sys:
            self.toolhead.max_velocity = self.sys_max_velocity
            self.toolhead.max_accel = self.sys_max_accel
            self.toolhead.kin.max_z_velocity = self.sys_max_z_velocity
            self.toolhead.kin.max_z_accel = self.sys_max_z_accel
            self.has_save_sys_acc = False
            return
        if not self.has_save_sys_acc:
            self.sys_max_velocity = self.toolhead.max_velocity
            self.sys_max_accel = self.toolhead.max_accel
            self.sys_max_z_velocity = self.toolhead.kin.max_z_velocity
            self.sys_max_z_accel = self.toolhead.kin.max_z_accel

            self.toolhead.max_velocity = self.run_max_velocity
            self.toolhead.max_accel = self.run_max_accel
            self.toolhead.kin.max_z_velocity = self.run_max_z_velocity
            self.toolhead.kin.max_z_accel = self.run_max_z_accel
            self.has_save_sys_acc = True
        pass    

    def enable_steps(self):
        self.print_msg('ENABLE_STEPS', 'Start enable_steps()...')
        for stepper in self.toolhead.get_kinematics().get_steppers():
            print_time = self.toolhead.get_last_move_time()
            stepper_enable = self.printer.lookup_object('stepper_enable')
            enable = stepper_enable.lookup_enable(stepper.get_name())
            was_enable = enable.is_motor_enabled()
            if not was_enable:
                enable.motor_enable(print_time)
                self.toolhead.dwell(0.100)
                self.delay_s(0.5) 
        pass 

    def disable_steps(self):
        self.print_msg('DISABLE_STEPS', 'Start disable_steps()...')
        for stepper in self.toolhead.get_kinematics().get_steppers():
            print_time = self.toolhead.get_last_move_time()
            stepper_enable = self.printer.lookup_object('stepper_enable')
            enable = stepper_enable.lookup_enable(stepper.get_name())
            was_enable = enable.is_motor_enabled()
            if was_enable:
                enable.motor_disable(print_time)
                self.toolhead.dwell(0.100)
                self.delay_s(0.5) 
        pass 

    def move(self, pos, speed, wait=True):
        
        if not self.shut_down:
            gcmd = 'G1 F%d X%.3f Y%.3f Z%.3f' % (speed * 60, pos[0], pos[1], pos[2]) if len(pos) >= 3 else 'G1 F%d X%.3f Y%.3f' % (speed * 60, pos[0], pos[1])
            self.print_msg('PRTOUCH_MOVE', 'Start Move, gcmd=' + gcmd)
            self.gcode.run_script_from_command(gcmd)
            if wait:
                self.toolhead.wait_moves()
            pass
    #endregion

    def set_fan_speed(self, fan_name='None', fan_spd=0.):
        self.print_msg('SET_FAN_SPEED', 'fan_name=%s, fan_spd=%f' % (fan_name, fan_spd))
        if fan_name == 'heater_fan':
            for key in self.printer.objects:
                if 'heater_fan' in key:
                    self.printer.objects[key].fan.set_speed_from_command(fan_spd)
                    break

        if fan_name == 'fan':
            if 'fan' in self.printer.objects:
                self.printer.lookup_object('fan').fan.set_speed_from_command(fan_spd)
            else:
                self.gcode.run_script_from_command('M106 P0 S%d' % (fan_spd * 255))
        pass

    def set_hot_temps(self, temp, wait=False, err=5):
        self.print_msg('SET_HOT_TEMPS', 'temp=%.2f, wait=%d, err=%f'% (temp, wait, err))
        self.pheaters.set_temperature(self.heater_hot, temp, False)
        if wait:
            while not self.shut_down and abs(self.heater_hot.target_temp - self.heater_hot.smoothed_temp) > err and self.heater_hot.target_temp > 0:
                self.delay_s(0.100) 
        pass

    def set_bed_temps(self, temp, wait=False, err=5):
        self.print_msg('SET_BED_TEMPS', 'temp=%.2f, wait=%d, err=%f'% (temp, wait, err))
        self.pheaters.set_temperature(self.heater_bed, temp, False)           
        if wait:
            while not self.shut_down and abs(self.heater_bed.target_temp - self.heater_bed.smoothed_temp) > err and self.heater_bed.target_temp > 0:
                self.delay_s(0.100)          
        pass

    def shake_motor(self, cnt):
        self.print_msg('SHAKE_MOTOR', 'cnt=%d' % cnt)
        now_pos = self.toolhead.get_position()
        max_z_velocity = self.toolhead.kin.max_z_velocity
        for i in range(int(cnt / 2)):
            self.gcode.run_script_from_command('G1 X%.2f Y%.2f Z%.2f F%d' % (now_pos[0] - self.shake_range, now_pos[1] - self.shake_range, now_pos[2] - self.shake_range / 2, int(60 * max_z_velocity * 0.25)))
            self.gcode.run_script_from_command('G1 X%.2f Y%.2f Z%.2f F%d' % (now_pos[0] + self.shake_range, now_pos[1] - self.shake_range, now_pos[2] + self.shake_range / 2, int(60 * max_z_velocity * 0.25)))
            self.gcode.run_script_from_command('G1 X%.2f Y%.2f Z%.2f F%d' % (now_pos[0] + self.shake_range, now_pos[1] + self.shake_range, now_pos[2] - self.shake_range / 2, int(60 * max_z_velocity * 0.25)))
            self.gcode.run_script_from_command('G1 X%.2f Y%.2f Z%.2f F%d' % (now_pos[0] - self.shake_range, now_pos[1] + self.shake_range, now_pos[2] + self.shake_range / 2, int(60 * max_z_velocity * 0.25)))
            while len(self.toolhead.move_queue.queue) >= 5:
                self.delay_s(0.010)
        self.move(now_pos, self.rdy_z_spd)
        pass

    def ck_and_manual_get_step(self):
        if len(self.step_res) == MAX_BUF_LEN:
            return
        self.ck_and_raise_error(len(self.step_res) < MAX_BUF_LEN / 4, PR_ERR_CODE_STEP_LOST_RUN_DATA, [len(self.step_res)])
        self.print_msg('CK_AND_MANUAL_GET_STEP', 'need=%d, recv=%d' % (MAX_BUF_LEN, len(self.step_res)))

        for i in range(0, MAX_BUF_LEN, 4):
            if len(self.step_res) > i and self.step_res[i]['index'] == i:
                continue
            self.print_msg('CK_AND_MANUAL_GET_STEP', 'Re trans index=%d' % i)
            params = self.manual_get_steps_cmd.send([self.step_oid, i])
            self.step_tri_time = params['tri_time'] / 10000.
            for j in range(4):
                sdir = {'tick': params['tick%d' % j] / 10000., 'step': params['step%d' % j], 'index': params['index']}
                self.step_res.insert(i + j, sdir)

        self.ck_and_raise_error(len(self.step_res) != MAX_BUF_LEN, PR_ERR_CODE_STEP_LOST_RUN_DATA, [len(self.step_res)])
        pass

    def ck_and_manual_get_pres(self):
        if len(self.pres_res) == MAX_BUF_LEN:
            return
        self.ck_and_raise_error(len(self.pres_res) < MAX_BUF_LEN / 4, PR_ERR_CODE_PRES_LOST_RUN_DATA, [len(self.pres_res)])

        self.print_msg('CK_AND_MANUAL_GET_PRES', 'need=%d, recv=%d' % (MAX_BUF_LEN, len(self.pres_res)))
        for i in range(0, MAX_BUF_LEN, 2):
            if len(self.pres_res) > i and self.pres_res[i]['index'] == i:
                continue
            self.print_msg('CK_AND_MANUAL_GET_PRES', 'Re trans index=%d' % i)
            params = self.manual_get_pres_cmd.send([self.step_oid, i])
            self.pres_tri_time = params['tri_time'] / 10000.
            self.pres_tri_chs = params['tri_chs']
            self.pres_buf_cnt = params['buf_cnt']
            for j in range(2):
                rdir = {'tick':params['tick_%d' % j] / 10000., 'ch0': params['ch0_%d' % j], 'ch1': params['ch1_%d' % j], 'ch2': params['ch2_%d' % j], 'ch3': params['ch3_%d' % j], 'index': params['index']}
                self.pres_res.insert(i + j, rdir)   

        self.ck_and_raise_error(len(self.pres_res) != MAX_BUF_LEN, PR_ERR_CODE_PRES_LOST_RUN_DATA, [len(self.pres_res)])
        pass

    def get_valid_ch(self):
        now_pos = self.toolhead.get_position()
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max  
        l_chs = []
        l_chs.append(math.sqrt((now_pos[0] - min_x) ** 2 + (now_pos[1] - min_y) ** 2) if (self.pres_tri_chs & 0x01) else max_x * max_y * 2)
        l_chs.append(math.sqrt((now_pos[0] - max_x) ** 2 + (now_pos[1] - min_y) ** 2) if (self.pres_tri_chs & 0x02) else max_x * max_y * 2)
        l_chs.append(math.sqrt((now_pos[0] - min_x) ** 2 + (now_pos[1] - max_y) ** 2) if (self.pres_tri_chs & 0x04) else max_x * max_y * 2)
        l_chs.append(math.sqrt((now_pos[0] - max_y) ** 2 + (now_pos[1] - max_y) ** 2) if (self.pres_tri_chs & 0x08) else max_x * max_y * 2)
        valid_ch = l_chs.index(min(l_chs))         
        self.print_msg('VALID_CH', 'Tri_mark=%d best_ch=%d Chs=' % (self.pres_tri_chs, valid_ch) + '  ' + str(l_chs))
        return valid_ch, l_chs       

    def cal_tri_data(self, start_step, start_pos_z, step_res, pres_res, oft_z=0):   

        # 0. Send Debut Msg.
        self.print_res()        
        # for i in range(self.pres_cnt):
        #     tmp_buf = []
        #     for j in range(len(pres_res)):
        #         tmp_buf.append(pres_res[j]['ch%d' % i])
        #     self.send_wave_tri(i, tmp_buf)
        #     pass
        # 1. Get Best Tri Ch
        max_x, max_y = self.bed_mesh.bmc.mesh_max
        _valid_ch, l_chs = self.get_valid_ch()
        out_mms = []
        for valid_ch in range(len(l_chs)):
            if l_chs[valid_ch] == max_x * max_y * 2:
                continue
            # 2. Copy Pres Tick And Data.
            pres_t_buf, pres_d_buf = [], []
            for i in range(len(pres_res)):
                pres_t_buf.append(pres_res[i]['tick'] - self.pres_tri_time)       
                pres_d_buf.append(pres_res[i]['ch%d' % valid_ch])
                pass
            # self.print_ary('CAL_TRI_TICK_CH%d' % valid_ch, pres_t_buf, len(pres_t_buf), 3)
            # self.print_ary('CAL_TRI_DATA_CH%d' % valid_ch, pres_d_buf, len(pres_d_buf), 0)

            # 3. Copy Step Tick And Data.
            step_t_buf, step_d_buf = [], []
            for i in range(len(step_res)):
                step_t_buf.append(step_res[i]['tick'] - self.step_tri_time)
                step_d_buf.append(step_res[i]['step'])
                pass
            # self.print_ary('CAL_TRI_TICK_CH%d' % valid_ch, step_t_buf, len(step_t_buf), 3)
            # self.print_ary('CAL_TRI_DATA_CH%d' % valid_ch, step_d_buf, len(step_d_buf), 0)

            # 4. Filter The Pres Data
            if not self.use_adc:
                for i in range(len(pres_d_buf) - 2):
                    d3_abs = [math.fabs(pres_d_buf[i]), math.fabs(pres_d_buf[i+1]), math.fabs(pres_d_buf[i+2])]
                    pres_d_buf[i] = pres_d_buf[i + d3_abs.index(min(d3_abs))]

                rc = 1. / 2. / math.pi / self.cal_hftr_cut
                coff = rc / (rc + 1. / (1000 / self.tri_acq_ms))
                _pres_d_buf = [p for p in pres_d_buf]
                pres_d_buf = [0]

                for i in range(1, len(_pres_d_buf)):
                    pres_d_buf.append((_pres_d_buf[i] - _pres_d_buf[i - 1] + pres_d_buf[-1]) * coff)
    
            for i in range(1, len(pres_d_buf)):
                pres_d_buf[i] = pres_d_buf[i - 1] * (1 - self.cal_lftr_k1) + pres_d_buf[i] * self.cal_lftr_k1
            self.print_ary('CAL_TRI_DATA_FILTER_CH%d' % valid_ch, pres_d_buf, len(pres_d_buf), 0)

            # 5. Cal The Pres Tri Index And Tick
            vals_p = [x for x in pres_d_buf]
            min_val, max_val = min(vals_p), max(vals_p)
            for i in range(len(vals_p)):
                vals_p[i] = (vals_p[i] - min_val) / (max_val - min_val)
            angle = math.atan((vals_p[-1] - vals_p[0]) / len(vals_p))
            sin_angle, cos_angle = math.sin(-angle), math.cos(-angle)
            for i in range(len(vals_p)):
                vals_p[i] = (i - 0) * sin_angle + (vals_p[i] - 0) * cos_angle + 0
            # self.print_ary('SINCOS', 'sincos = ', vals_p, len(vals_p), 2)
            pres_tri_index = vals_p.index(min(vals_p))
            pres_tri_tick = pres_t_buf[pres_tri_index]
            # 6. Cal The Step Tri Index And Tick
            step_tri_index = MAX_BUF_LEN - 1
            step_tri_tick = step_t_buf[step_tri_index]
            for i in range(len(step_t_buf) - 1):
                if ((step_t_buf[i] <= pres_tri_tick <= step_t_buf[i + 1]) or (step_t_buf[i] == pres_tri_tick)) and step_d_buf[i] != 0:
                    step_tri_index = i
                    step_tri_tick = step_t_buf[step_tri_index]
                    break
            out_step = step_d_buf[-1]
            if 0 < step_tri_index < len(step_res) - 1:
                out_step = step_d_buf[step_tri_index] + (step_d_buf[step_tri_index + 1] - step_d_buf[step_tri_index]) * (pres_tri_tick - step_tri_tick) / (step_t_buf[step_tri_index + 1] - step_t_buf[step_tri_index])
            out_val_mm = start_pos_z - (start_step - out_step) * self.mm_per_step + oft_z
            self.print_msg('TRI_PRES_MSG', 'start_pres=%d, tri_pres=%d, end_pres=%d, pres_tri_index=%d, pres_tri_tick=%.3f' % (pres_d_buf[0], pres_d_buf[pres_tri_index], pres_d_buf[-1], pres_tri_index, pres_tri_tick))
            self.print_msg('TRI_STEP_MSG', 'start_step=%d, tri_step=%d, end_step=%d, step_tri_index=%d, step_tri_tick=%.3f' % (start_step,    out_step,                   step_d_buf[-1], step_tri_index, step_tri_tick))
            self.print_msg('TRI_OUT_MM', 'mm_pre_step=%f, out_mm=%f' % (self.mm_per_step, out_val_mm))
            out_mms.append(out_val_mm)
        self.print_ary('OUT_MMS', out_mms, len(out_mms), 2)
        return sum(out_mms) / len(out_mms) # out_val_mm

    def get_step_cnts(self, run_dis, run_spd):
        if not self.mm_per_step:
            self.get_mm_per_step()
        step_cnt = int(run_dis / self.mm_per_step)
        step_us = int(((run_dis / run_spd) * 1000 * 1000) / step_cnt)
        acc_ctl_cnt = int(self.acc_ctl_mm / self.mm_per_step)
        self.print_msg('GET_STEP_CNTS', 'run_dis=%.2f, run_spd=%.2f, step_cnt=%d, step_us=%d acc_ctl_cnt=%d' % (run_dis, run_spd, step_cnt, step_us, acc_ctl_cnt))
        return step_cnt, step_us, acc_ctl_cnt
    
    def get_best_rdy_z(self, rdy_x, rdy_y, base_pos=None):
        if not base_pos:
            base_pos = self.rdy_pos
        p_left = [base_pos[0][0], rdy_y, 0]
        p_right = [base_pos[2][0], rdy_y, 0]
        p_mid = [rdy_x, rdy_y, 0]
        p_left = self.get_linear2(base_pos[0], base_pos[1], p_left, False)
        p_right = self.get_linear2(base_pos[2], base_pos[3], p_right, False)
        p_mid = self.get_linear2(p_left, p_right, p_mid, True)
        self.print_msg('GET_BEST_RDY_Z', "Src=%s, x=%.2f, y=%.2f, cal_z=%.2f" % (('RDY' if base_pos == self.rdy_pos else 'GAP'), rdy_x, rdy_y, p_mid[2]))
        return p_mid[2] if p_mid[2] < self.bed_max_err else self.bed_max_err
    
    def get_mm_per_step(self):
        if self.mm_per_step:
            return
        for stepper in self.toolhead.get_kinematics().get_steppers():
            if stepper.is_active_axis('z'):
                self.mm_per_step = self.step_base * stepper.get_step_dist()                
                self.print_msg('GET_MM_PER_STEP', str(stepper.get_step_dist()))
        pass

    def run_to_next(self, nextpos, wait=True):
        self.print_msg('RUN_TO_NEXT', 'nextpos=%s, wait=%d' % (str(nextpos), wait))
        nextpos_z = self.get_best_rdy_z(nextpos[0], nextpos[1]) + self.best_above_z
        self.move(nextpos[:2] + [nextpos_z], self.rdy_xy_spd, wait)
        pass

    def env_self_check(self, force=False):
        # 1. PR_ERR_CODE_SWAP_PIN_DETECTI
        self.write_swap_prtouch_cmd.send([self.pres_oid, 0])
        params0 = self.read_swap_prtouch_cmd.send([self.step_oid])
        self.write_swap_prtouch_cmd.send([self.pres_oid, 1])
        params1 = self.read_swap_prtouch_cmd.send([self.step_oid])       
        self.ck_and_raise_error(not params0 or not params1 or params0['sta'] != 0 or params1['sta'] != 1, 
                                PR_ERR_CODE_SWAP_PIN_DETECTI, [self.pres_swap_pin, self.step_swap_pin])
        self.print_msg('DEBUG', '--Self Test 1 = PR_ERR_CODE_SWAP_PIN_DETECTI, Pass!!--', force) 

        if not self.need_self_check and not force:
            return  
    
        # 2. PR_ERR_CODE_PRES_READ_DATA_TIMEOUT
        self.deal_avgs_prtouch_cmd.send([self.pres_oid, 0])
        self.pres_res = []
        self.read_pres_prtouch_cmd.send([self.pres_oid, self.tri_acq_ms, 32 + 8])
        start_tick_s = time.time()
        while ((time.time() - start_tick_s) < (1.5 * (self.tri_acq_ms / 1000.) * 64)) and len(self.pres_res) < 32:
            self.delay_s(0.010)
        self.read_pres_prtouch_cmd.send([self.pres_oid, self.tri_acq_ms, 0])
        self.ck_and_raise_error(len(self.pres_res) < 32, PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, [32, len(self.pres_res)])

        pnt_tick, pnt_vals = [], [[], [], [], []]
        for i in range(4, len(self.pres_res) - 4):
            pnt_tick.append(self.pres_res[i]['tick'] / 10000.)
            for j in range(self.pres_cnt):
                pnt_vals[j].append(self.pres_res[i]['ch%d' % j])
        tr = 0
        for i in range(1, len(pnt_tick)):
            tr += pnt_tick[i] - pnt_tick[i - 1]
        self.print_msg('SELF_CHECK_TICK', str(pnt_tick))
        self.print_msg('SELF_CHECK_DATA', str(pnt_vals))
        self.ck_and_raise_error(tr / (len(pnt_tick) - 1) > 2 * self.tri_acq_ms, PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, [self.tri_acq_ms, tr / (len(pnt_tick) - 1)])
        self.print_msg('DEBUG', '--Self Test 2 = PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, Pass!!--', force)
        
        # 3. PR_ERR_CODE_PRES_VAL_IS_CONSTANT
        for i in range(self.pres_cnt): 
            sums, avg = 0, sum(pnt_vals[i]) / len(pnt_vals[i])
            for j in range(len(pnt_vals[i])):
                pnt_vals[i][j] -= avg
                sums += math.fabs(pnt_vals[i][j])
            self.ck_and_raise_error(not sums, PR_ERR_CODE_PRES_VAL_IS_CONSTANT)
        self.print_msg('DEBUG', '--Self Test 3 = PR_ERR_CODE_PRES_VAL_IS_CONSTANT, Pass!!--', force)    
     
        # 4. PR_ERR_CODE_PRES_NOISE_TOO_BIG
        for i in range(self.pres_cnt):
            big_cnt = 0
            for j in range(len(pnt_vals[i])):
                big_cnt += (1 if math.fabs(pnt_vals[i][j]) > (self.tri_min_hold if not self.use_adc else 200) else 0)
            self.ck_and_raise_error(big_cnt > len(pnt_vals[i]) / 2, PR_ERR_CODE_PRES_NOISE_TOO_BIG)
        self.print_msg('DEBUG', '--Self Test 4 = PR_ERR_CODE_PRES_NOISE_TOO_BIG, Pass!!--', force=force)
        
        # 4. PR_ERR_CODE_PRES_NOT_BE_SENSED
        self.enable_steps()
        self.deal_avgs_prtouch_cmd.send([self.pres_oid, 16])
        now_pos = self.toolhead.get_position()
        self.toolhead.set_position(now_pos[:2] + [0, now_pos[3]], homing_axes=[2])
        self.pres_res = []
        self.read_pres_prtouch_cmd.send([self.pres_oid, self.tri_acq_ms, 32 + 8])
        self.shake_motor(self.shake_cnt)
        while ((time.time() - start_tick_s) < (1.5 * (self.tri_acq_ms / 1000.) * 64)) and len(self.pres_res) < 32:
            self.delay_s(0.010)
        self.read_pres_prtouch_cmd.send([self.pres_oid, self.tri_acq_ms, 0])
        self.ck_and_raise_error(len(self.pres_res) < 32, PR_ERR_CODE_PRES_READ_DATA_TIMEOUT, [32, len(self.pres_res)])    
        pnt_tick, pnt_vals = [], [[], [], [], []]
        for i in range(4, len(self.pres_res) - 4):
            pnt_tick.append(self.pres_res[i]['tick'] / 10000.)
            for j in range(self.pres_cnt):
                pnt_vals[j].append(self.pres_res[i]['ch%d' % j])
        for i in range(self.pres_cnt):
            low_cnt = 0 
            for j in range(len(pnt_vals[i])):
                low_cnt += (1 if abs(pnt_vals[i][j]) < (200 if self.use_adc else 500) else 0)
            self.ck_and_raise_error(low_cnt > len(pnt_vals[i]) / 2, PR_ERR_CODE_PRES_NOT_BE_SENSED)
        self.print_msg('DEBUG', '--Self Test 5 = PR_ERR_CODE_PRES_NOT_BE_SENSED, Pass!!--', force) 
        pass

    def probe_ready(self):
        self.print_msg('PROBE_READY', 'Start probe_ready()...')
        if self.jump_probe_ready:
            self.jump_probe_ready = False
            return False
        self.ck_g28ed()
        for i in range(len(self.rdy_pos)):
            self.rdy_pos[i][2] = self.bed_max_err
        now_pos = self.toolhead.get_position()
        self.move(now_pos[:2] + [self.bed_max_err, now_pos[3]], self.rdy_z_spd)
        for i in range(4):
            self.print_msg('PROBE_READY', 'Start Probe Point=%s' % str(self.rdy_pos[i]))
            self.move(self.rdy_pos[i], self.rdy_xy_spd)                
            self.rdy_pos[i][2] = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, True, 5, 3, True)
            pass
        self.print_msg('RDY_POS', "[00=%.2f, 01=%.2f, 11=%.2f, 10=%.2f]" % (self.rdy_pos[0][2], self.rdy_pos[1][2], self.rdy_pos[2][2], self.rdy_pos[3][2]))
        return True

    def safe_move_z(self, run_sta, run_dis, run_spd, run_rdo, tri_call_back = None):
        self.print_msg('SAFE_MOVE_Z', 'run_sta=%d, run_dis=%f, run_spd=%f, run_rdo=%f' % (run_sta, run_dis, run_spd, run_rdo))
        run_dir = 1 if run_dis > 0 else 0
        run_dis = math.fabs(run_dis)   

        self.safe_move_z_tri_call_back = tri_call_back    

        self.start_step_prtouch_cmd.send([self.step_oid, run_dir, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
        self.start_pres_prtouch_cmd.send([self.pres_oid, run_dir, 0, 0, 0, 0, 0, 0, 0])

        if run_sta == 1:
            self.step_res, self.pres_res = [], []
            self.enable_steps()            
            if run_spd == 0 or run_dis == 0 or run_rdo == 0:
                return
            
            self.deal_avgs_prtouch_cmd.send([self.pres_oid, 8])
            step_cnt, step_us, acc_ctl = self.get_step_cnts(run_dis, run_spd)
    
            if step_cnt == 0 or step_us == 0 or acc_ctl == 0:
                return
            self.safe_move_z_all_cnt = step_cnt
            self.start_pres_prtouch_cmd.send([self.pres_oid, run_dir, self.tri_acq_ms, self.tri_send_ms, self.tri_need_cnt, 
                                              int(self.tri_hftr_cut * 1000), int(self.tri_lftr_k1 * 1000) if self.use_adc else int(self.tri_lftr_k1 * 1000 / run_rdo), 
                                              self.tri_min_hold if self.use_adc else int(self.tri_min_hold * run_rdo), self.tri_max_hold if self.use_adc else int(self.tri_max_hold * run_rdo)])
            self.start_step_prtouch_cmd.send([self.step_oid, run_dir, self.tri_send_ms, step_cnt, step_us, acc_ctl, self.low_spd_nul, self.send_step_duty, 0])
        pass

    # ===================== Statische Kontaktbestimmung =====================
    def _static_pre_window(self):
        # Wie beim Mesh-Punkt: auf Soll+0,5 heizen, beim Erreichen von Soll aus, mind. static_heater_off_ms
        # warten und bis Soll abkuehlen. Gibt das Soll zurueck (zum Wiederherstellen) oder None.
        h = self.heater_bed
        if h is None or h.target_temp <= 0:
            return None
        T0 = h.target_temp
        tmo = self.static_win_timeout
        self.pheaters.set_temperature(h, T0 + 0.5, False)
        t0 = time.time()
        while h.smoothed_temp < T0 and time.time() - t0 < tmo:
            self.delay_s(0.1)
        self.pheaters.set_temperature(h, 0., False)
        t_off = time.time()
        while time.time() - t_off < tmo:
            if time.time() - t_off >= self.static_heater_off_ms / 1000. and h.smoothed_temp <= T0:
                break
            self.delay_s(0.1)
        self.print_msg('STATIC_WINDOW', 'vor Antastung: aus->mess %.1fs, T=%.2f' % (time.time() - t_off, h.smoothed_temp), True)
        return T0

    def _static_goto(self, z, spd):
        # Exakte Z-Bewegung ueber den Toolhead (ohne G-Code-Transformation/Mesh), wartet auf Abschluss
        pos = self.toolhead.get_position()
        pos[2] = z
        self.toolhead.move(pos, spd)
        self.toolhead.wait_moves()

    def _static_move_steps(self, run_dir, step_cnt, spd):
        # Faehrt exakt step_cnt prtouch-Schritte (mm_per_step) ohne Kraft-Trigger.
        if step_cnt <= 0:
            return
        step_us = max(50, int((self.mm_per_step / spd) * 1000 * 1000))
        acc = max(1, min(int(self.acc_ctl_mm / self.mm_per_step), step_cnt))
        self.step_res = []
        self.start_step_prtouch_cmd.send([self.step_oid, run_dir, self.tri_send_ms, step_cnt, step_us, acc, self.low_spd_nul, self.send_step_duty, 0])
        self.delay_s(step_cnt * step_us / 1000000. * 1.5 + 0.05)
        self.start_step_prtouch_cmd.send([self.step_oid, run_dir, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
        self.step_res = []

    def _static_force(self, cnt):
        params = self.deal_avgs_prtouch_cmd.send([self.pres_oid, cnt])
        return float(sum([params['ch%d' % i] for i in range(self.pres_cnt)]))

    def _static_linfit(self, pts):
        n = float(len(pts))
        sx = sum([p[0] for p in pts]); sy = sum([p[1] for p in pts])
        sxx = sum([p[0] * p[0] for p in pts]); sxy = sum([p[0] * p[1] for p in pts])
        den = n * sxx - sx * sx
        if den == 0:
            return None
        b = (n * sxy - sx * sy) / den
        a = (sy - b * sx) / n
        return a, b

    def _static_ema_ready(self):
        reactor = self.printer.get_reactor()
        reactor.register_timer(self._static_ema_tick, reactor.NOW)

    def _static_ema_tick(self, eventtime):
        try:
            h = self.heater_bed
            if h is None or h.target_temp <= 0 or abs(h.smoothed_temp - h.target_temp) > 1.0:
                self._static_pwm_ema = None
            elif self._bed_hold_old_ctl is None:
                v = h.last_pwm_value
                if self._static_pwm_ema is None:
                    self._static_pwm_ema = v
                else:
                    self._static_pwm_ema += (v - self._static_pwm_ema) * (0.5 / self.static_pwm_tau_s)
        except Exception:
            pass
        return eventtime + 0.5

    def _bed_hold_start(self, force_duty=None):
        h = self.heater_bed
        if h is None or self._bed_hold_old_ctl is not None or h.target_temp <= 0:
            return None
        ctl = h.control
        duty = self._static_pwm_ema
        if duty is None:
            duty = h.last_pwm_value
        if force_duty is not None:
            duty = force_duty
        duty = max(0., min(h.get_max_power(), duty))
        _tgt = h.target_temp
        self._bed_hold_old_ctl = h.set_control(_StaticConstHeaterCtl(h, duty))
        h.alter_target(_tgt)  # set_control() setzt target auf 0 -> wiederherstellen
        self._bed_hold_target = _tgt
        self.print_msg('STATIC_BED_HOLD', 'start duty=%.4f temp=%.2f' % (duty, h.smoothed_temp), True)
        return duty

    def _bed_hold_end(self):
        h = self.heater_bed
        if h is None or self._bed_hold_old_ctl is None:
            return
        _tgt = getattr(self, "_bed_hold_target", h.target_temp)
        h.set_control(self._bed_hold_old_ctl)
        h.alter_target(_tgt)
        self._bed_hold_old_ctl = None
        self.print_msg('STATIC_BED_HOLD', 'end temp=%.2f' % h.smoothed_temp, True)

    def cmd_STATIC_BED_HOLD(self, gcmd):
        if gcmd.get_int('S', 1):
            fd = gcmd.get_float('D', None)
            d = self._bed_hold_start(fd)
            gcmd.respond_info('STATIC_BED_HOLD duty=%s' % str(d))
        else:
            self._bed_hold_end()
            gcmd.respond_info('STATIC_BED_HOLD aus')

    def _static_window_open(self, T0):
        # Bett auf T0+win_up, Heizung aus, Mindestwartezeit, dann bis T0+win_meas abkuehlen lassen
        h = self.heater_bed
        hi = T0 + self.static_win_up
        self.pheaters.set_temperature(h, hi + self.static_win_boost, False)
        t0 = time.time()
        while h.smoothed_temp < hi - 0.15 and time.time() - t0 < self.static_win_timeout:
            self.delay_s(0.2)
        self.pheaters.set_temperature(h, 0., False)
        t_off = h.smoothed_temp
        self.delay_s(self.static_heater_off_ms / 1000.)
        t0 = time.time()
        while h.smoothed_temp > T0 + self.static_win_meas and time.time() - t0 < self.static_win_timeout:
            self.delay_s(0.2)
        return t_off, h.smoothed_temp

    def _static_mesh_point(self, x, y, hover):
        self.move([x, y, hover], self.rdy_xy_spd)
        z = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, False, 1, 1, True)
        return z, time.time()

    cmd_STATIC_MESH_help = 'Mesh per Stillstands-Messung in Abkuehlfenstern mit Referenzpunkt'
    def cmd_STATIC_MESH(self, gcmd):
        nx = gcmd.get_int('X', 6, minval=3, maxval=15)
        ny = gcmd.get_int('Y', nx, minval=3, maxval=15)
        prof = gcmd.get('PROFILE', 'static')
        per_win = gcmd.get_int('PER_WINDOW', 6, minval=1, maxval=50)
        win_low = gcmd.get_float('LOW', 0.5)
        hover = gcmd.get_float('HOVER', 1.5, minval=0.5, maxval=10.)
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max
        min_x = gcmd.get_float('MIN_X', min_x); min_y = gcmd.get_float('MIN_Y', min_y)
        max_x = gcmd.get_float('MAX_X', max_x); max_y = gcmd.get_float('MAX_Y', max_y)
        ref_x = gcmd.get_float('REF_X', min_x + (max_x - min_x) / 2.)
        ref_y = gcmd.get_float('REF_Y', min_y + (max_y - min_y) / 2.)
        h = self.heater_bed
        T0 = h.target_temp
        if T0 <= 0:
            raise gcmd.error('STATIC_MESH: Bett muss auf Solltemperatur geregelt sein (z.B. M190 S70)')
        if 'z' not in self.toolhead.get_status(self.printer.get_reactor().monotonic())['homed_axes']:
            raise gcmd.error('STATIC_MESH: zuerst G28')
        xs = [min_x + (max_x - min_x) * i / (nx - 1.) for i in range(nx)]
        ys = [min_y + (max_y - min_y) * j / (ny - 1.) for j in range(ny)]
        order = []
        for j in range(ny):
            row = list(range(nx)) if j % 2 == 0 else list(range(nx - 1, -1, -1))
            for i in row:
                order.append((i, j))
        self.get_mm_per_step()
        self.enable_steps()
        old_mesh = self.bed_mesh.get_mesh()
        self.bed_mesh.set_mesh(None)
        res = {}
        idx, win_no = 0, 0
        self._static_no_window = True
        t_start = time.time()
        try:
            while idx < len(order):
                win_no += 1
                t_off, t_meas = self._static_window_open(T0)
                r1, tr1 = self._static_mesh_point(ref_x, ref_y, hover)
                batch = []
                while idx < len(order) and len(batch) < per_win and h.smoothed_temp > T0 - win_low:
                    i, j = order[idx]
                    z, t = self._static_mesh_point(xs[i], ys[j], hover)
                    batch.append((i, j, z, t))
                    idx += 1
                r2, tr2 = self._static_mesh_point(ref_x, ref_y, hover)
                t_end = h.smoothed_temp
                for (i, j, z, t) in batch:
                    f = (t - tr1) / (tr2 - tr1) if tr2 > tr1 else 0.
                    res[(i, j)] = z - (r1 + (r2 - r1) * f)
                self.print_msg('STATIC_MESH', 'Fenster %d: %d Punkte (%d/%d), T aus=%.2f start=%.2f ende=%.2f, Ref %.4f -> %.4f (Drift %.4f)' %
                               (win_no, len(batch), idx, len(order), t_off, t_meas, t_end, r1, r2, r2 - r1), True)
                if not batch:
                    raise gcmd.error('STATIC_MESH: Fenster ohne Messpunkt (Abkuehlung zu schnell?)')
        finally:
            self._static_no_window = False
            self.pheaters.set_temperature(h, T0, False)
        matrix = [[res[(i, j)] for i in range(nx)] for j in range(ny)]
        params = {'min_x': min_x, 'max_x': max_x, 'min_y': min_y, 'max_y': max_y,
                  'x_count': nx, 'y_count': ny, 'mesh_x_pps': 2, 'mesh_y_pps': 2,
                  'algo': 'bicubic' if (nx >= 4 and ny >= 4) else 'lagrange', 'tension': 0.2}
        z_mesh = _bm_mod.ZMesh(params, self.printer)
        z_mesh.build_mesh(matrix)
        self.bed_mesh.set_mesh(z_mesh)
        self.bed_mesh.pmgr.save_profile(prof)
        flat = [v for r in matrix for v in r]
        self.print_msg('STATIC_MESH', 'Fertig in %.1f min, %d Fenster, Profil "%s" gespeichert (SAVE_CONFIG/CXSAVE_CONFIG zum Sichern). Spanne %.4f mm' %
                       ((time.time() - t_start) / 60., win_no, prof, max(flat) - min(flat)), True)
        for j in range(ny - 1, -1, -1):
            self.print_msg('STATIC_MESH_ROW', 'y=%.1f: ' % ys[j] + ' '.join(['%+.4f' % v for v in matrix[j]]), True)

    def cmd_PRTOUCH_SET(self, gcmd):
        spd = gcmd.get_float('SPEED', None, minval=0.1, maxval=10.)
        st = gcmd.get_int('STATIC', None)
        for key, attr, conv in (('SETTLE_MS', 'static_settle_ms', int), ('STEP_MM', 'static_step_mm', float),
                                ('AVG', 'static_avg_cnt', int), ('PRE_MM', 'static_pre_mm', float),
                                ('NEED_PTS', 'static_need_pts', int), ('COARSE_SPEED', 'static_coarse_speed', float),
                                ('STATIC_SPEED', 'static_speed', float)):
            v = gcmd.get(key, None)
            if v is not None:
                setattr(self, attr, conv(v))
        if spd is not None:
            self.tri_z_down_spd = spd
            self.tri_z_fine_spd = spd
        if st is not None:
            self.static_probe = bool(st)
        gcmd.respond_info('PRTOUCH_SET: speed=%.2f fine=%.2f static_probe=%s settle_ms=%d step_mm=%.4f avg=%d pre_mm=%.3f need_pts=%d coarse=%.2f static_speed=%.2f' %
                          (self.tri_z_down_spd, self.tri_z_fine_spd, str(self.static_probe), self.static_settle_ms, self.static_step_mm,
                           self.static_avg_cnt, self.static_pre_mm, self.static_need_pts, self.static_coarse_speed, self.static_speed))

    def _static_thermal_params(self, gcmd):
        h = self.heater_bed
        t_meas = gcmd.get_float('T_MEAS', h.target_temp if h.target_temp > 0 else 0.)
        p = {'t_meas': t_meas,
             't_hi': gcmd.get_float('T_HI', t_meas + 0.5),
             'travel': gcmd.get_float('TRAVEL', 1.0, minval=0.3, maxval=10.),
             'above': gcmd.get_float('ABOVE', 0.25, minval=0.05, maxval=5.),
             'min_off': gcmd.get_float('MIN_OFF', self.static_heater_off_ms / 1000., minval=0., maxval=120.),
             'off_delta': gcmd.get_float('OFF_DELTA', 0., minval=0., maxval=2.),
             'tol': gcmd.get_float('TOL', 0., minval=0., maxval=1.),
             'pulse': gcmd.get_int('PULSE', 0),
             'peak_over': gcmd.get_float('PEAK_OVER', 0.08, minval=0., maxval=1.),
             'pulse_len': gcmd.get_float('PULSE_LEN', 3.5, minval=0., maxval=20.),
             'pulse_k': gcmd.get_float('PULSE_K', 2.0, minval=0., maxval=20.),
             'duty': gcmd.get_float('DUTY', 0., minval=0., maxval=1.)}
        return p

    def _static_thermal_point(self, x, y, pred, p, label=''):
        # Ein Messpunkt, immer gleich: auf t_hi heizen + anfahren, bei t_meas (steigend) aus,
        # mind. min_off warten und bis t_meas abkuehlen, auf pred+above absenken,
        # grob (static_coarse_speed) + Stillstands-Messung, sofort wieder t_hi, hochfahren.
        h = self.heater_bed
        tmo = self.static_win_timeout
        thermal = p['t_meas'] > 0
        if thermal and not p.get('pulse'):
            self.pheaters.set_temperature(h, p['t_hi'], False)
        self.move([x, y, pred + p['travel']], self.rdy_xy_spd)
        t_off = time.time(); temp_off = h.smoothed_temp; peak = temp_off
        if thermal and p.get('pulse') == 4:
            st = getattr(self, '_p4', None)
            now = time.time()
            tc = h.smoothed_temp
            R0, R1, G, AD = 0.183, 0.122, 0.6, 0.3
            if st is None or st.get('t') is None or now - st['t'] > 120.:
                # Neustart der Regelung (erster Punkt / lange Pause): aktuelle Temperatur, kein Restimpuls
                L = st['L'] if st is not None else 0.036
                tl, e, pp = tc, 0., 0.
            else:
                L = st['L']
                tl, e, pp = st['T'], now - st['t'], st['p']
                if st.get('Tp') is not None:
                    L = max(0.01, min(0.08, L - AD * (tl - st['Tp']) / max(10., st['dt'])))
            fix = p['min_off'] + 1.
            plen = (G * (p['t_meas'] - tl) - R1 * pp + L * (e + fix)) / (R0 - L)
            plen = max(0., min(15., plen))
            if plen > 0.05:
                self.pheaters.set_temperature(h, min(105., h.max_temp - 2.), False)
                self.delay_s(plen)
            self.pheaters.set_temperature(h, 0., False)
            t_off = time.time(); temp_off = tc; peak = h.smoothed_temp
            while time.time() - t_off < p['min_off']:
                peak = max(peak, h.smoothed_temp)
                self.delay_s(0.1)
            dt_pred = e + plen + fix
            self._p4 = {'L': L, 'p': plen, 'Tp': tl + R0 * plen + R1 * pp - L * dt_pred, 'dt': dt_pred, 'T': None, 't': None}
            self._p4_info = ' imp=%.2fs L=%.4f' % (plen, L)
        elif thermal and p.get('pulse') == 3:
            duty = getattr(self, '_ff_duty', None) or p['duty'] or 0.13
            now = time.time()
            last = getattr(self, '_ff_last', None)
            dt = (now - last) if last else 30.
            plen = max(0., min(15., duty * dt))
            tc = h.smoothed_temp
            if plen > 0.05:
                self.pheaters.set_temperature(h, min(105., h.max_temp - 2.), False)
                self.delay_s(plen)
            self.pheaters.set_temperature(h, 0., False)
            self._ff_last = time.time()
            t_off = time.time(); temp_off = tc; peak = h.smoothed_temp
            while time.time() - t_off < p['min_off']:
                peak = max(peak, h.smoothed_temp)
                self.delay_s(0.1)
        elif thermal and p.get('pulse') == 2:
            plen = getattr(self, '_pulse_len', None)
            if plen is None:
                plen = p['pulse_len']
            tc = h.smoothed_temp
            if plen > 0:
                self.pheaters.set_temperature(h, min(105., h.max_temp - 2.), False)
                self.delay_s(plen)
            self.pheaters.set_temperature(h, 0., False)
            t_off = time.time(); temp_off = tc; peak = h.smoothed_temp
            while time.time() - t_off < p['min_off']:
                peak = max(peak, h.smoothed_temp)
                self.delay_s(0.1)
            err = p['t_meas'] - h.smoothed_temp
            self._pulse_len = max(0.5, min(15., plen + p['pulse_k'] * err))
        elif thermal and p.get('pulse'):
            lo = p['t_meas'] - max(p['tol'], 0.03)
            rate = getattr(self, '_pulse_rate', 0.10)
            for _try in range(5):
                tc = h.smoothed_temp
                need = p['t_meas'] + p['peak_over'] - tc
                dur = 0.
                if need > 0.02:
                    dur = max(0.3, min(20., need / max(0.01, rate)))
                    self.pheaters.set_temperature(h, min(105., h.max_temp - 2.), False)
                    self.delay_s(dur)
                self.pheaters.set_temperature(h, 0., False)
                t_off = time.time(); temp_off = tc; peak = h.smoothed_temp
                while time.time() - t_off < tmo:
                    peak = max(peak, h.smoothed_temp)
                    if time.time() - t_off >= p['min_off'] and h.smoothed_temp <= p['t_meas'] + p['tol'] \
                            and (h.smoothed_temp < peak - 0.005 or dur == 0.):
                        break
                    self.delay_s(0.1)
                if dur > 0. and peak - tc > 0.02:
                    rate = 0.6 * rate + 0.4 * ((peak - tc) / dur)
                    self._pulse_rate = rate
                if h.smoothed_temp >= lo:
                    break
                self.print_msg('STATIC_POINT', 'zu kalt (%.2f) -> Nachimpuls, Rate %.3f C/s' % (h.smoothed_temp, rate), True)
        elif thermal:
            lo = p['t_meas'] - max(p['tol'], 0.03)
            for _try in range(4):
                self.pheaters.set_temperature(h, p['t_hi'], False)
                t0 = time.time()
                while h.smoothed_temp < p['t_meas'] - p['off_delta'] and time.time() - t0 < tmo:
                    self.delay_s(0.1)
                self.pheaters.set_temperature(h, 0., False)
                t_off = time.time(); temp_off = h.smoothed_temp; peak = temp_off
                while time.time() - t_off < tmo:
                    peak = max(peak, h.smoothed_temp)
                    if time.time() - t_off >= p['min_off'] and h.smoothed_temp <= p['t_meas'] + p['tol']:
                        break
                    self.delay_s(0.1)
                if h.smoothed_temp >= lo:
                    break
                self.print_msg('STATIC_POINT', 'zu kalt (%.2f < %.2f) -> nachheizen' % (h.smoothed_temp, lo), True)
        temp_meas = h.smoothed_temp
        t_meas_time = time.time()
        self.move([x, y, pred + p['above']], self.rdy_z_spd)
        old_nw = self._static_no_window
        self._static_no_window = True
        try:
            z = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, False, 1, 1, True)
        finally:
            self._static_no_window = old_nw
            if thermal and not p.get('pulse'):
                self.pheaters.set_temperature(h, p['t_hi'], False)
        self.move([x, y, z + p['travel']], self.rdy_z_spd)
        self.print_msg('STATIC_POINT', '%s (%.0f,%.0f): z=%.4f  T aus=%.2f peak=%.2f mess=%.2f, aus->mess %.1fs' %
                       (label, x, y, z, temp_off, peak, temp_meas, time.time() - t_off), True)
        self._static_last_T = temp_meas
        if thermal and p.get('pulse') == 4 and getattr(self, '_p4', None) is not None:
            self._p4['T'] = temp_meas
            self._p4['t'] = t_meas_time
            self.print_msg('STATIC_PULSE', '%s:%s Tmess=%.2f Tvorhersage=%.2f' % (label, self._p4_info, temp_meas, self._p4['Tp']), True)
        return z

    def _static_point_retry(self, x, y, pred, p, label, tries):
        cands = []
        z = None
        for k in range(tries):
            z = self._static_thermal_point(x, y, pred, p, label if k == 0 else label + ' WDH')
            if getattr(self, '_static_last_ok', True):
                return z
            c = getattr(self, '_static_last_cand', None)
            if c is None:
                continue
            for c2 in cands:
                if abs(c - c2) <= self.static_agree_tol:
                    zm = 0.5 * (c + c2)
                    self._static_last_ok = True
                    self.print_msg('STATIC_POINT', '%s (%.0f,%.0f): Uebereinstimmung %.4f / %.4f -> z=%.4f gueltig' % (label, x, y, c2, c, zm), True)
                    return zm
            cands.append(c)
        if cands:
            cs = sorted(cands)
            n = len(cs)
            z = cs[n // 2] if n % 2 else 0.5 * (cs[n // 2 - 1] + cs[n // 2])
            self.print_msg('STATIC_POINT', '%s (%.0f,%.0f): keine Uebereinstimmung, Kandidaten %s -> Median %.4f (ungueltig)' % (label, x, y, ' '.join('%.4f' % v for v in cands), z), True)
        return z

    def cmd_STATIC_HOME(self, gcmd):
        # Vollstaendiges Homing erzwingen; Z laeuft ueber _HOME_Z -> STATIC_HOME_Z
        self.gcode.run_script_from_command('M84')
        self.gcode.run_script_from_command('G28')

    def cmd_STATIC_HOME_Z(self, gcmd):
        h = self.heater_bed
        p = self._static_thermal_params(gcmd)
        coarse_spd = gcmd.get_float('COARSE_SPEED', 1.0, minval=0.1, maxval=5.)
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max
        cx = gcmd.get_float('X', min_x + (max_x - min_x) / 2.)
        cy = gcmd.get_float('Y', min_y + (max_y - min_y) / 2.)
        # 1) grob nach alter Methode
        sv = (self.static_probe, self.tri_z_down_spd, self.tri_z_fine_spd)
        self.static_probe = False
        self.tri_z_down_spd = coarse_spd
        self.tri_z_fine_spd = coarse_spd
        try:
            self.run_G28_Z(True)
        finally:
            self.static_probe, self.tri_z_down_spd, self.tri_z_fine_spd = sv
        # 2) exakte Messung in der Mitte (bei beheiztem Bett mit Temperaturablauf)
        self.get_mm_per_step()
        self.enable_steps()
        mesh = self.bed_mesh.get_mesh()
        self.bed_mesh.set_mesh(None)
        tries = gcmd.get_int('TRIES', 3, minval=1, maxval=5)
        try:
            z = self._static_point_retry(cx, cy, 0.0, p, 'HOME', tries)
        finally:
            if p['t_meas'] > 0:
                self.pheaters.set_temperature(h, p['t_meas'], False)
            self.bed_mesh.set_mesh(mesh)
        if not getattr(self, '_static_last_ok', True):
            raise gcmd.error('STATIC_HOME_Z: exakte Messung in der Mitte nach %d Versuchen ungueltig - Homing abgebrochen (kein unsicherer Nullpunkt)' % tries)
        # 3) Nullpunkt: gemessener Kontakt wird Z=0
        pos = self.toolhead.get_position()
        self.toolhead.set_position([pos[0], pos[1], pos[2] - z, pos[3]], homing_axes=[2])
        self.print_msg('STATIC_HOME', 'Nullpunkt korrigiert um %.4f mm (exakter Kontakt bei grob-Z %.4f), thermisch=%s T=%.1f' %
                       (-z, z, str(p['t_meas'] > 0), p['t_meas']), True)

    def cmd_STATIC_MESH_AVG(self, gcmd):
        # Mittelt STATIC_MESH2-Laeufe per Ausgleichsrechnung (static_fit): ungueltige Messungen raus,
        # Versatz je Lauf, Temperatur auf T_REF (TEMP=auto|on|off). Ohne Rohdaten: einfaches Mittel der Profile.
        names = [n.strip() for n in gcmd.get('PROFILES').split(',') if n.strip()]
        prof = gcmd.get('PROFILE')
        add = gcmd.get_float('ADD', 0.)
        remove = gcmd.get_int('REMOVE', 1)
        warn_sd = gcmd.get_float('WARN_SD', 0.02)
        mode = gcmd.get('TEMP', 'auto').lower()
        t_ref = gcmd.get_float('T_REF', 70.)
        if mode not in ('auto', 'on', 'off'):
            raise gcmd.error('STATIC_MESH_AVG: TEMP=auto|on|off')
        pm = self.bed_mesh.pmgr
        profs = pm.get_profiles()
        if not names:
            raise gcmd.error('STATIC_MESH_AVG: PROFILES fehlt')
        store = getattr(self, '_static_runs', {})
        if all(n in store for n in names):
            nx, ny = store[names[0]]['nx'], store[names[0]]['ny']
            params = dict(store[names[0]]['params'])
            for n in names:
                if store[n]['nx'] != nx or store[n]['ny'] != ny:
                    raise gcmd.error('STATIC_MESH_AVG: Raster von "%s" passt nicht' % n)
            runs = [store[n]['raw'] for n in names]
            for n, r in zip(names, runs):
                self.print_msg('STATIC_MESH_AVG', 'Lauf %s: %d von %d Messungen gueltig' % (n, sum(1 for v in r.values() if v[2]), len(r)), True)
            f, f0, f1 = _sfit.best(runs, nx, ny, mode, t_ref)
            self.print_msg('STATIC_MESH_AVG', 'ohne Temperatur: Einzelstreuung %.4f mm' % f0['sd'], True)
            if f1 is not None:
                self.print_msg('STATIC_MESH_AVG', 'mit Temperatur: Einzelstreuung %.4f mm, c=%.4f mm/C' % (f1['sd'], f1['c']), True)
            minv = min(min(r) for r in f['nvalid'])
            self.print_msg('STATIC_MESH_AVG', 'gewaehlt: %s; Versatz je Lauf %s; gueltige Werte pro Punkt min %d; Fehler Mittel ca. %.4f mm' %
                           ('mit Temperatur' if f is f1 else 'ohne Temperatur', ' '.join('%+.4f' % o for o in f['offs']), minv,
                            f['sd'] / max(1., float(len(runs))) ** 0.5), True)
            if f['missing']:
                self.gcode.respond_info('!! STATIC_MESH_AVG: %d Punkte ohne gueltige Messung (Notbehelf Mittelwert): %s' % (len(f['missing']), str(f['missing'])))
            if f['sd'] > warn_sd:
                self.gcode.respond_info('!! STATIC_MESH_AVG: Streuung %.4f mm > %.3f - Messung pruefen!' % (f['sd'], warn_sd))
            avg = [[v + add for v in row] for row in f['mesh']]
        else:
            self.print_msg('STATIC_MESH_AVG', 'keine Rohdaten (nach Neustart?) - einfaches Mittel der Profile', True)
            mats = []
            params = None
            for n in names:
                if n not in profs:
                    raise gcmd.error('STATIC_MESH_AVG: Profil "%s" nicht vorhanden' % n)
                mp = dict(profs[n]['mesh_params'])
                if params is None:
                    params = mp
                mats.append([list(r) for r in profs[n]['points']])
            ny = len(mats[0]); nx = len(mats[0][0])
            avg = [[sum(m[j][i] for m in mats) / len(mats) + add for i in range(nx)] for j in range(ny)]
        z_mesh = _bm_mod.ZMesh(params, self.printer)
        z_mesh.build_mesh(avg)
        self.bed_mesh.set_mesh(z_mesh)
        pm.save_profile(prof)
        if remove:
            for n in names:
                if n != prof:
                    pm.remove_profile(n)
                    store.pop(n, None)
        flat = [v for r in avg for v in r]
        self.print_msg('STATIC_MESH_AVG', 'Profil "%s" aus %s + %.4f, Spanne %.4f mm, aktiv' % (prof, ','.join(names), add, max(flat) - min(flat)), True)

    def cmd_STATIC_MESH2(self, gcmd):
        nx = gcmd.get_int('X', 6, minval=3, maxval=15)
        ny = gcmd.get_int('Y', nx, minval=3, maxval=15)
        prof = gcmd.get('PROFILE', 'static')
        h = self.heater_bed
        p = self._static_thermal_params(gcmd)
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max
        min_x = gcmd.get_float('MIN_X', min_x); min_y = gcmd.get_float('MIN_Y', min_y)
        max_x = gcmd.get_float('MAX_X', max_x); max_y = gcmd.get_float('MAX_Y', max_y)
        if 'z' not in self.toolhead.get_status(self.printer.get_reactor().monotonic())['homed_axes']:
            raise gcmd.error('STATIC_MESH2: zuerst STATIC_HOME')
        xs = [min_x + (max_x - min_x) * i / (nx - 1.) for i in range(nx)]
        ys = [min_y + (max_y - min_y) * j / (ny - 1.) for j in range(ny)]
        order = []
        for j in range(ny):
            row = list(range(nx)) if j % 2 == 0 else list(range(nx - 1, -1, -1))
            for i in row:
                order.append((i, j))
        self.get_mm_per_step()
        self.enable_steps()
        self.bed_mesh.set_mesh(None)
        res = {}
        tpt = {}
        refs = []
        self._ff_last = None
        self._ff_duty = p['duty'] if p['duty'] > 0 else self._static_pwm_ema
        self.print_msg('STATIC_MESH2', 'Duty fuer Impulse: %s (gleitendes PID-Mittel %s)' % (str(self._ff_duty), str(self._static_pwm_ema)), True)
        pred = 0.0
        add = gcmd.get_float('ADD', 0.)
        ref_every = gcmd.get_int('REF_EVERY', 6, minval=0)
        tries = gcmd.get_int('TRIES', 3, minval=1, maxval=5)
        rawd = {}
        ref_x = gcmd.get_float('REF_X', min_x + (max_x - min_x) / 2.)
        ref_y = gcmd.get_float('REF_Y', min_y + (max_y - min_y) / 2.)
        t_start = time.time()
        try:
            cur = self.toolhead.get_position()
            if cur[2] < pred + p['travel']:
                self.move(cur[:2] + [pred + p['travel']], self.rdy_z_spd)
            if ref_every > 0:
                rz = self._static_thermal_point(ref_x, ref_y, 0.0, p, 'REF')
                if not getattr(self, '_static_last_ok', True):
                    rz = self._static_thermal_point(ref_x, ref_y, 0.0, p, 'REF-WDH')
                if getattr(self, '_static_last_ok', True):
                    refs.append((time.time(), rz))
            for n, (i, j) in enumerate(order):
                z = self._static_point_retry(xs[i], ys[j], pred, p, 'Punkt %d/%d' % (n + 1, len(order)), tries)
                res[(i, j)] = z
                tpt[(i, j)] = time.time()
                rawd[(i, j)] = (z, float(getattr(self, '_static_last_T', 0.)), bool(getattr(self, '_static_last_ok', True)))
                if not rawd[(i, j)][2]:
                    self.print_msg('STATIC_MESH2', 'Punkt (%.0f,%.0f) nach %d Versuchen ungueltig - wird beim Mitteln ausgelassen' % (xs[i], ys[j], tries), True)
                pred = z
                if ref_every > 0 and ((n + 1) % ref_every == 0 or n + 1 == len(order)):
                    rz = self._static_thermal_point(ref_x, ref_y, 0.0, p, 'REF')
                    if not getattr(self, '_static_last_ok', True):
                        rz = self._static_thermal_point(ref_x, ref_y, 0.0, p, 'REF-WDH')
                    if getattr(self, '_static_last_ok', True):
                        refs.append((time.time(), rz))
            if len(refs) >= 2:
                r0 = refs[0][1]
                for key in res:
                    t = tpt[key]
                    rz = refs[-1][1]
                    for a, b in zip(refs[:-1], refs[1:]):
                        if a[0] <= t <= b[0]:
                            rz = a[1] + (b[1] - a[1]) * (t - a[0]) / max(1e-6, b[0] - a[0])
                            break
                    res[key] = res[key] - (rz - r0)
                self.print_msg('STATIC_MESH2', 'Referenz-Drift: ' + ' '.join(['%+.4f' % (r[1] - r0) for r in refs]), True)
        finally:
            if p['t_meas'] > 0:
                self.pheaters.set_temperature(h, p['t_meas'], False)
        matrix = [[res[(i, j)] + add for i in range(nx)] for j in range(ny)]
        params = {'min_x': min_x, 'max_x': max_x, 'min_y': min_y, 'max_y': max_y,
                  'x_count': nx, 'y_count': ny, 'mesh_x_pps': 2, 'mesh_y_pps': 2,
                  'algo': 'bicubic' if (nx >= 4 and ny >= 4) else 'lagrange', 'tension': 0.2}
        z_mesh = _bm_mod.ZMesh(params, self.printer)
        z_mesh.build_mesh(matrix)
        self.bed_mesh.set_mesh(z_mesh)
        self.bed_mesh.pmgr.save_profile(prof)
        if not hasattr(self, '_static_runs'):
            self._static_runs = {}
        self._static_runs[prof] = {'nx': nx, 'ny': ny, 'params': dict(params), 'raw': dict(rawd)}
        self.print_msg('STATIC_MESH2', 'Ungueltige Punkte in diesem Lauf: %d von %d' % (sum(1 for v in rawd.values() if not v[2]), len(rawd)), True)
        flat = [v for r in matrix for v in r]
        self.print_msg('STATIC_MESH2', 'Zeit pro Punkt %.1f s (ADD=%.4f, T_HI=%.2f OFF_DELTA=%.2f MIN_OFF=%.1f TOL=%.2f)' %
                       ((time.time() - t_start) / max(1, len(order)), add, p['t_hi'], p['off_delta'], p['min_off'], p['tol']), True)
        self.print_msg('STATIC_MESH2', 'Fertig in %.1f min, Profil "%s" (nicht in printer.cfg gesichert). Spanne %.4f mm' %
                       ((time.time() - t_start) / 60., prof, max(flat) - min(flat)), True)
        for j in range(ny - 1, -1, -1):
            self.print_msg('STATIC_MESH2_ROW', 'y=%.1f: ' % ys[j] + ' '.join(['%+.4f' % v for v in matrix[j]]), True)

    def static_refine(self, start_z, approx_z):
        # static_refine v2: Bett in kleinen Schritten gegen die Duese, nach jedem Schritt Kraft im
        # Stillstand mitteln. Grundlinie (inkl. linearer Drift) per Geradenfit, Kontakt = mehrere
        # Punkte in Folge deutlich von der Grundlinie in Kontaktrichtung. Kontaktpunkt = Schnitt
        # Grundlinie / Kontaktgerade. Kehrt immer exakt nach start_z zurueck.
        mmps = self.mm_per_step
        k = max(1, int(round(self.static_step_mm / mmps)))
        pre_mm = getattr(self, '_static_pre_cur', None) or self.static_pre_mm
        approach = int((start_z - approx_z - pre_mm) / mmps)
        if approach < 0:
            approach = 0
        max_steps = int((pre_mm + self.static_post_mm) / mmps)
        wait_s = self.static_settle_ms / 1000. + self.static_avg_cnt * self.tri_acq_ms / 1000.
        csign = -1.0  # Kontakt -> Kraftsumme wird negativer (gemessen)
        self.start_pres_prtouch_cmd.send([self.pres_oid, 0, 0, 0, 0, 0, 0, 0, 0])
        moved = 0
        pts = []
        _bed_saved = None
        _bed_held = False
        if self.static_bed_hold and not self._static_no_window and self.heater_bed is not None and self.heater_bed.target_temp > 0:
            _bed_held = self._bed_hold_start() is not None
            self.delay_s(self.static_bed_hold_ms / 1000.)
        elif self.static_heater_off and not self._static_no_window and self.heater_bed is not None and self.heater_bed.target_temp > 0:
            _bed_saved = self.heater_bed.target_temp
            if self.static_win_up > 0:
                _hi = _bed_saved + self.static_win_up
                self.pheaters.set_temperature(self.heater_bed, _hi + self.static_win_boost, False)
                _t0 = time.time()
                while self.heater_bed.smoothed_temp < _hi - 0.15 and time.time() - _t0 < self.static_win_timeout:
                    self.delay_s(0.2)
            self.pheaters.set_temperature(self.heater_bed, 0., False)
            self.print_msg('STATIC_WINDOW', 'Heizung aus bei %.2f C (Soll %.1f), warte %d ms' % (self.heater_bed.smoothed_temp, _bed_saved, self.static_heater_off_ms), True)
            self.delay_s(self.static_heater_off_ms / 1000.)
            _t0 = time.time()
            while self.heater_bed.smoothed_temp > _bed_saved + self.static_win_meas and time.time() - _t0 < self.static_win_timeout:
                self.delay_s(0.2)
            self.print_msg('STATIC_WINDOW', 'Messstart bei %.2f C' % self.heater_bed.smoothed_temp, True)
        result = approx_z
        self._static_last_ok = False
        self._static_last_cand = None
        first_c, consec, sig, thr, why = None, 0, 0., 0., ''
        early = False
        acc_idx, base_final = [], []
        try:
            self._static_goto(start_z - approach * mmps, self.static_speed)
            moved += approach
            self.delay_s(0.3)
            while True:
                self.delay_s(wait_s)
                tot = self._static_force(self.static_avg_cnt)
                z = start_z - moved * mmps
                pts.append([z, tot])
                n = len(pts)
                if first_c is None:
                    if len(acc_idx) < 6:
                        acc_idx.append(n - 1)
                        if n == 6 and (pts[5][1] - pts[0][1]) * csign > 2. * self.static_contact_cnt:
                            early = True
                            why = 'zu_frueher_kontakt'
                            break
                    else:
                        bidx = acc_idx[-8:]
                        bpts = [pts[i] for i in bidx]
                        fb = self._static_linfit(bpts)
                        if fb is not None:
                            res = [(p[1] - (fb[0] + fb[1] * p[0])) for p in bpts]
                            sig = max(300., math.sqrt(sum([r * r for r in res]) / max(1, len(res) - 2)))
                            thr = max(float(self.static_contact_cnt), 6. * sig)
                            r_now = (tot - (fb[0] + fb[1] * z)) * csign
                            if r_now > thr:
                                consec += 1
                            else:
                                consec = 0
                                if abs(r_now) < max(2. * sig, 0.5 * self.static_contact_cnt):
                                    acc_idx.append(n - 1)
                            if consec >= 3:
                                first_c = n - 3
                                base_final = bidx
                if first_c is not None:
                    if n - first_c >= self.static_need_pts:
                        why = 'ok'
                        break
                _ref_force = pts[0][1]
                if len(acc_idx) >= 3:
                    _fbl = self._static_linfit([pts[i] for i in acc_idx[-8:]])
                    if _fbl is not None:
                        _ref_force = _fbl[0] + _fbl[1] * z
                if math.fabs(tot - _ref_force) > self.static_force_limit:
                    why = 'kraftlimit'
                    break
                if moved - approach >= max_steps:
                    why = 'weg_ende'
                    break
                self._static_goto(start_z - (moved + k) * mmps, self.static_speed)
                moved += k
        finally:
            self._static_goto(start_z, self.static_speed * 2)
            if _bed_saved is not None:
                self.pheaters.set_temperature(self.heater_bed, _bed_saved, False)
            if _bed_held:
                self._bed_hold_end()
        try:
            if first_c is None:
                raise ValueError('kein Kontakt erkannt (%s, sig=%.0f thr=%.0f)' % (why, sig, thr))
            base_pts = [pts[i] for i in base_final] if base_final else pts[max(0, first_c - 8):first_c]
            cont_pts = pts[first_c:]
            if len(base_pts) < 5 or len(cont_pts) < 3:
                raise ValueError('zu wenige Punkte base=%d cont=%d' % (len(base_pts), len(cont_pts)))
            fb = self._static_linfit(base_pts)
            fc = self._static_linfit(cont_pts)
            if fb is None or fc is None or (fc[1] - fb[1]) == 0:
                raise ValueError('Fit fehlgeschlagen')
            zc = (fb[0] - fc[0]) / (fc[1] - fb[1])
            z_lo = pts[min(len(pts) - 1, first_c + 1)][0]
            z_hi = pts[max(0, first_c - 4)][0]
            if not (z_lo - 0.002 <= zc <= z_hi + 0.002):
                raise ValueError('Schnittpunkt ausserhalb [%.4f..%.4f]: %.4f' % (z_lo, z_hi, zc))
            if math.fabs(zc - approx_z) > self.static_max_dev:
                raise ValueError('Abweichung zu gross: zc=%.4f approx=%.4f' % (zc, approx_z))
            self._static_last_cand = zc
            if fc[1] / 1000. < self.static_min_slope:
                raise ValueError('Kontaktsteigung %.0f/um zu flach oder positiv (Grenze -%.0f/um, drift=%.0f/um, Kandidat zc=%.4f)' % (-fc[1] / 1000., self.static_min_slope, fb[1] / 1000., zc))
            result = zc
            self._static_last_ok = True
            self.print_msg('STATIC_PROBE', 'approx=%.4f static=%.4f diff=%.4f pts=%d contact_from=%d sig=%.0f thr=%.0f drift=%.0f/um slope=%.0f/um' %
                           (approx_z, zc, zc - approx_z, len(pts), first_c, sig, thr, fb[1] / 1000., -fc[1] / 1000.), True)
        except Exception as e:
            self.print_msg('STATIC_PROBE', 'Fallback auf approx=%.4f (%s)' % (approx_z, str(e)), True)
        self.print_msg('STATIC_PTS', ' '.join(['%.4f:%d' % (p[0], int(p[1])) for p in pts]), True)
        if early and getattr(self, '_static_pre_cur', None) is None:
            self.print_msg('STATIC_PROBE', 'Kontakt zu frueh -> Wiederholung mit Vorlauf %.3f mm' % (2. * pre_mm), True)
            self._static_pre_cur = 2. * pre_mm
            try:
                return self.static_refine(start_z, approx_z)
            finally:
                self._static_pre_cur = None
        return result

    def run_step_prtouch(self, down_min_z, probe_min_3err, rt_last=False, pro_cnt=3, crt_cnt=3, fast_probe=False, tri_min_hold=None, tri_max_hold=None):
        fast_probe=False
        _static_saved_spd = None
        _win_T0 = None
        if self.static_probe and self.static_heater_off and not self._static_no_window:
            _win_T0 = self._static_pre_window()
            if _win_T0 is not None:
                self._static_no_window = True
        if self.static_probe:
            pro_cnt, crt_cnt = 1, 1
            _static_saved_spd = self.tri_z_down_spd
            self.tri_z_down_spd = self.static_coarse_speed
        if not tri_min_hold or not tri_max_hold:
            tri_min_hold = self.tri_min_hold
            tri_max_hold = self.tri_max_hold
        tri_base_radio = 1.0
        res_z = []
        now_pos = self.toolhead.get_position()
        lost_min_cnt = 0
        self.print_msg('RUN_STEP_PRTOUCH', 'down_min_z=%f, probe_min_3err=%f, rt_last=%d, pro_cnt=%d, crt_cnt=%d, fast_probe=%d, tri_min_hold=%d, tri_max_hold=%d' % 
                       (down_min_z, probe_min_3err, rt_last, pro_cnt, crt_cnt, fast_probe, tri_min_hold, tri_max_hold))
        for i in range(pro_cnt):
            self.step_res, self.pres_res = [], []
            self.deal_avgs_prtouch_cmd.send([self.pres_oid, 8])
            step_cnt_down, step_us_down, acc_ctl_cnt = self.get_step_cnts(self.g29_down_min_z, self.tri_z_down_spd)
            step_us_down = int(step_us_down * 0.8) if (i == 0 and not self.use_adc) else step_us_down
            self.start_pres_prtouch_cmd.send([self.pres_oid, 0, self.tri_acq_ms, self.tri_send_ms, self.tri_need_cnt, 
                                              int(self.tri_hftr_cut * 1000), int(self.tri_lftr_k1 * 1000) if self.use_adc else int(self.tri_lftr_k1 * 1000 / tri_base_radio), 
                                              tri_min_hold if self.use_adc else int(tri_min_hold * tri_base_radio), tri_max_hold if self.use_adc else int(tri_max_hold * tri_base_radio)])
            self.start_step_prtouch_cmd.send([self.step_oid, 0, self.tri_send_ms, step_cnt_down, step_us_down, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
            t_last = time.time()
            while (time.time() - t_last < (down_min_z / self.tri_z_down_spd + 10)) and (len(self.step_res) != MAX_BUF_LEN or len(self.pres_res) != MAX_BUF_LEN):
                self.delay_s(0.010)
            self.start_step_prtouch_cmd.send([self.step_oid, 0, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
            self.start_pres_prtouch_cmd.send([self.pres_oid, 0, 0, 0, 0, 0, 0, 0, 0])
            self.ck_and_manual_get_step()
            self.ck_and_manual_get_pres()
            tri_base_radio += (0 if (self.pres_buf_cnt >= (MAX_BUF_LEN / 2) or self.use_adc) else 0.25)
            self.print_msg('RUN_STEP_PRTOUCH', 'pres_buf_cnt = %d, tri_base_radio = %f' % (self.pres_buf_cnt, tri_base_radio))
            step_par_down, pres_par_down, tri_time_down = [x for x in self.step_res], [x for x in self.pres_res], [self.pres_tri_time, self.step_tri_time]
            res_z.append(self.cal_tri_data(step_cnt_down, now_pos[2], step_par_down, pres_par_down, -lost_min_cnt * self.mm_per_step))
            
            can_rt = True if (i == 1 and not self.use_adc and math.fabs(res_z[0] - res_z[1]) < 0.05 and crt_cnt != pro_cnt) else False
            can_rt = True if (can_rt and tri_base_radio <= 1.0) else (i == (crt_cnt - 1)) and (max(res_z) - min(res_z) <= probe_min_3err)

            up_min_z = (step_cnt_down - self.step_res[-1]['step']) * self.mm_per_step
            step_cnt_up, step_us_up, acc_ctl_cnt = self.get_step_cnts(up_min_z, self.tri_z_up_spd)
            step_cnt_up = int(step_cnt_down - self.step_res[-1]['step'])

            if fast_probe and pro_cnt > 2: 
                if i == 0 and up_min_z > self.best_above_z / 2:
                    _step_cnt_up = (self.best_above_z / 2) / self.mm_per_step
                    lost_min_cnt = step_cnt_up - _step_cnt_up
                    step_cnt_up = int(_step_cnt_up)
                elif i == pro_cnt - 1 or can_rt:
                    step_cnt_up += int(lost_min_cnt)

            self.step_res, self.pres_res = [], []
            self.start_step_prtouch_cmd.send([self.step_oid, 1, self.tri_send_ms, step_cnt_up, step_us_up, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
            # if can_rt: # and rt_last:
            #     break
            t_last = time.time()
            while (time.time() - t_last < (down_min_z / self.tri_z_down_spd + 5)) and (len(self.step_res) != MAX_BUF_LEN):
                self.delay_s(0.010)
            self.start_step_prtouch_cmd.send([self.step_oid, 1, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
            self.ck_and_manual_get_step()
            if can_rt:
                break
        res_z.sort()
        self.print_ary('RES_Z', res_z, len(res_z))
        res = res_z[int((len(res_z) - 1) / 2)] if len(res_z) != 2 else (res_z[0] + res_z[1]) / 2
        if _static_saved_spd is not None:
            self.tri_z_down_spd = _static_saved_spd
        if self.static_probe:
            try:
                res = self.static_refine(now_pos[2], res)
            finally:
                if _win_T0 is not None:
                    self._static_no_window = False
                    self.pheaters.set_temperature(self.heater_bed, _win_T0, False)
        return res

    def run_gap_prtouch(self, zero_pos=0, valid_ch=0):
        now_pos = self.toolhead.get_position()
        self.move(now_pos[:2] + [zero_pos + self.gap_dis_range / 2, now_pos[3]], self.rdy_z_spd)
        
        read_cnt = int(((self.gap_dis_range / self.z_gap_spd) + 5.) / (self.tri_acq_ms * 0.001))
        step_cnt, step_us, acc_ctl_cnt = self.get_step_cnts(self.gap_dis_range, self.z_gap_spd)
        acc_ctl_cnt = int(0) # action
        gap_zs = []
        for i in range(3):
            self.step_res, self.pres_res = [], []
            # 1. Down
            self.read_pres_prtouch_cmd.send([self.pres_oid, self.tri_acq_ms, read_cnt])            
            self.start_step_prtouch_cmd.send([self.step_oid, 0, self.tri_send_ms, step_cnt, step_us, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 1])
            t_last = time.time()
            while (time.time() - t_last < (self.gap_dis_range / self.tri_z_down_spd + 5)) and (len(self.step_res) != MAX_BUF_LEN):
                self.delay_s(0.010)
            self.start_step_prtouch_cmd.send([self.step_oid, 0, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
            self.read_pres_prtouch_cmd.send([self.pres_oid, self.tri_acq_ms, 0])      
            self.ck_and_raise_error(len(self.step_res) != MAX_BUF_LEN, PR_ERR_CODE_STEP_LOST_RUN_DATA, [len(self.step_res)])  
            self.ck_and_raise_error(len(self.pres_res) <= 0, PR_ERR_CODE_PRES_LOST_RUN_DATA, [len(self.pres_res)])
            # 3. Cal
            pres_tick, pres_data, pres_data_abs = [], [], []

            for i in range(len(self.pres_res)):
                pres_tick.append(self.pres_res[i]['tick'] / 10000.)
                pres_data.append(self.pres_res[i]['ch%d' % valid_ch])
                pres_data_abs.append(abs(pres_data[-1]))
            self.send_wave_tri(valid_ch, pres_data)

            mid_index = pres_data_abs.index(max(pres_data_abs))
            mid_index = mid_index if mid_index >= 1 else 1
            mid_index = mid_index if mid_index <= (len(pres_data_abs) - 2) else (len(pres_data_abs) - 2)
            mid_tick = pres_tick[mid_index]

            pres_tick_l, pres_tick_r = pres_tick[:mid_index], pres_tick[mid_index:][::-1]
            pres_data_l, pres_data_r = pres_data[:mid_index], pres_data[mid_index:][::-1]

            pres_data_l = [i * -1 for i in pres_data_l] if pres_data_l[0] > pres_data_l[-1] else pres_data_l
            pres_data_r = [i * -1 for i in pres_data_r] if pres_data_r[0] > pres_data_r[-1] else pres_data_r
            # self.print_ary('PRES_TICK_L', pres_tick_l, len(pres_tick_l), 3)
            # self.print_ary('PRES_DATA_L', pres_data_l, len(pres_data_l), 0)
            # self.print_ary('PRES_TICK_R', pres_tick_r, len(pres_tick_r), 3)            
            # self.print_ary('PRES_DATA_R', pres_data_r, len(pres_data_r), 0)

            min_val, max_val = min(pres_data_l), max(pres_data_l)
            for i in range(len(pres_data_l)):
                pres_data_l[i] = (pres_data_l[i] - min_val) / (max_val - min_val)
            # self.print_ary('NORM_PRES_DATA_L', pres_data_l, len(pres_data_l), 3)   
            angle = math.atan((pres_data_l[-1] - pres_data_l[0]) / len(pres_data_l))
            sin_angle, cos_angle = math.sin(-angle), math.cos(-angle)
            for i in range(len(pres_data_l)):
                pres_data_l[i] = (i - 0) * sin_angle + (pres_data_l[i] - 0) * cos_angle + 0  
            l_index = pres_data_l.index(min(pres_data_l))                
            # self.print_ary('CYCLE_PRES_DATA_L', pres_data_l, len(pres_data_l), 3)

            min_val, max_val = min(pres_data_r), max(pres_data_r)
            for i in range(len(pres_data_r)):
                pres_data_r[i] = (pres_data_r[i] - min_val) / (max_val - min_val)
            # self.print_ary('NORM_PRES_DATA_R',pres_data_r, len(pres_data_r), 3)    
            angle = math.atan((pres_data_r[-1] - pres_data_r[0]) / len(pres_data_r))
            sin_angle, cos_angle = math.sin(-angle), math.cos(-angle)
            for i in range(len(pres_data_r)):
                pres_data_r[i] = (i - 0) * sin_angle + (pres_data_r[i] - 0) * cos_angle + 0
            r_index = pres_data_r.index(min(pres_data_r))   
            # self.print_ary('CYCLE_PRES_DATA_R',  pres_data_r, len(pres_data_r), 3)    

            l_tick = pres_tick_l[l_index]
            r_tick = pres_tick_r[r_index]

            gap_z = ((r_tick - mid_tick) - (mid_tick - l_tick)) * self.z_gap_spd

            # self.print_msg('CAL_GAPS', 'l_tick=%f, mid_tick=%f, r_tick=%f, (r_tick - mid_tick)=%f, (mid_tick - l_tick)=%f, ((r_tick - mid_tick) - (mid_tick - l_tick))=%f, gap=%f' 
            #                % (l_tick, mid_tick, r_tick, (r_tick - mid_tick), (mid_tick - l_tick), ((r_tick - mid_tick) - (mid_tick - l_tick)), gap_z))

            gap_z = gap_z if gap_z <= 0.1 else 0.1
            gap_z = gap_z if gap_z >= 0.0 else 0.0

            gap_zs.append(gap_z)
        
        gap_zs.sort()
        self.print_ary('GAP_ZS', gap_zs, len(gap_zs), 3, False)

        self.move(now_pos, self.rdy_z_spd)
        return gap_zs[int(len(gap_zs) / 2)]

    def bed_mesh_post_proc(self, last_point):
        x_cnt = self.bed_mesh.bmc.mesh_config['x_count']
        y_cnt = self.bed_mesh.bmc.mesh_config['y_count']
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max

        res1 = self.bed_mesh.bmc.probe_helper.results
        res1.append(last_point)

        self.print_msg('BED_MESH_POST_PROC', 'Before=' + str(res1))

        # 1. Check Error Point
        for r in range(3):
            res_yx = []
            for l in range(y_cnt):
                res_yx.append((res1[int(l * x_cnt):int(l * x_cnt + x_cnt)])[::int(1 if (l % 2 == 0) else -1)])

            err_ps = []
            max_tan = self.bed_max_err * 2 * 1.2 / min([(max_x - min_x), (max_y - min_y)])
            for i in range(len(res_yx)):
                for j in range(len(res_yx[i])):
                    mid_p = res_yx[i][j]
                    rdn_p = [res_yx[i - 1][j] if i >= 1 else mid_p, res_yx[i + 1][j] if i < x_cnt - 1 else mid_p,
                            res_yx[i][j - 1] if j >= 1 else mid_p, res_yx[i][j + 1] if j < y_cnt - 1 else mid_p]
                    err_cnt = 0
                    for m in range(len(rdn_p)):
                        if rdn_p[m] != mid_p and (math.fabs(rdn_p[m][2] - mid_p[2])) / max([math.fabs(rdn_p[m][0] - mid_p[0]), math.fabs(rdn_p[m][1] - mid_p[1])]) > max_tan:
                            err_cnt += 1 
                    if err_cnt >= 2 and mid_p not in err_ps:
                        err_ps.append(mid_p)
                        self.print_msg('ERR_POINT', str(rdn_p))
            self.print_msg('RE_PROBE_POINT', str(err_ps))
            # self.ck_and_raise_error(r == 2 and len(err_ps) > 0, PR_ERR_CODE_CAL_ERR_POINT, err_ps)
            for i in range(len(err_ps)):
                self.run_to_next(err_ps[i])
                err_ps[i][2] = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, True, 5, 3, True, tri_min_hold=int(self.tri_min_hold * 2), tri_max_hold=int(self.tri_max_hold * 1.5))

        # 2. Resize tilt
        for i in range(len(res1)):
            gap_z = 0 if not self.need_measure_gap else self.get_best_rdy_z(res1[i][0], res1[i][1], self.gap_pos)
            res1[i][2] += (gap_z + self.noz_ex_com)
            res1[i][2] += (1 - (res1[i][1] - min_y) / (max_y - min_y)) * (2 * self.tilt_corr_dis) - self.tilt_corr_dis

        # 3. Resize Mid Z
        mid_z = self.noz_ex_com
        if (x_cnt % 2 == 1) and (y_cnt % 2 == 1):
            mid_z = res1[int(len(res1) / 2)][2]
        else:
            if (x_cnt % 2 == 0) and (y_cnt % 2 == 0):
                axi = [[x_cnt / 2 - 1, y_cnt / 2 - 1], [x_cnt / 2, y_cnt / 2 - 1], [x_cnt / 2 - 1, y_cnt / 2, [x_cnt / 2, y_cnt / 2]]]
            elif x_cnt % 2 == 1:
                axi = [[int(x_cnt / 2), y_cnt / 2 - 1], [int(x_cnt / 2), y_cnt / 2]]
            elif y_cnt % 2 == 1:
                axi = [[x_cnt / 2 - 1, int(y_cnt / 2)], [x_cnt / 2, int(y_cnt / 2)]]

            mid_z = 0
            
            for i in range(len(axi)):
                mid_z += res1[int(axi[i][0] + axi[i][1] * x_cnt)][2]
            mid_z /= len(axi)

        if mid_z < self.noz_ex_com:
            mid_z = self.noz_ex_com - mid_z
            for i in range(len(res1)):
                res1[i][2] += mid_z

        self.print_msg('BED_MESH_POST_PROC', 'After=' + str(res1))
        del res1[-1]
        pass

    def check_bed_mesh(self, auto_g29=True):
        self.print_msg('CK_BED_MESH', 'Start check_bed_mesh()...')
        self.ck_g28ed()  
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max
        mesh = self.bed_mesh.get_mesh()
        self.bed_mesh.set_mesh(None)
        self.print_msg('CK_BED_MESH', 'Start probe_ready()...')
        self.probe_ready()
        self.jump_probe_ready = True
        if self.use_adc:
            self.set_fan_speed('heater_fan', self.fan_heat_min_spd)
        self.set_fan_speed('fan', 0.0)
        if mesh:
            self.bed_mesh.set_mesh(mesh)
            err_cnt, errs = 0, []

            for i in range(4):
                mesh_z = self.bed_mesh.z_mesh.calc_z(self.rdy_pos[i][0], self.rdy_pos[i][1]) - self.noz_ex_com - ((1 - (self.rdy_pos[i][1] - min_y) / (max_y - min_y)) * (2 * self.tilt_corr_dis) - self.tilt_corr_dis)
                errs.append(abs(self.rdy_pos[i][2] + self.gap_pos[i][2] - mesh_z))
                err_cnt += (1 if errs[i] > self.check_bed_mesh_max_err else 0)
                self.print_msg('CK_BED_MESH', 'P%d = [x=%.2f, y=%.2f, mest_z=%.2f, probe_z=%.2f, err_z=%.2f]' % (i, self.rdy_pos[i][0], self.rdy_pos[i][1], mesh_z, self.rdy_pos[i][2], errs[i]))    
        
            save_version = 0 if not self.stored_profs else self.stored_profs.getint('version', default=0)
            self.print_msg('CK_BED_MESH', 'Now Version=%d, Cfg Version=%d' % (PR_VERSION, save_version))
            err_cnt = err_cnt if save_version == PR_VERSION else 4
            if err_cnt < 2:
                self.print_msg('DEBUG', "check_bed_mesh: Pass!!")
                return
            self.ck_and_raise_error(not auto_g29, PR_ERR_CODE_CK_BED_MESH_OUT_RANGE, [[errs[0], errs[1],errs[2], errs[3]], self.check_bed_mesh_max_err])
            self.print_msg('DEBUG', 'check_bed_mesh: Due to the great change of the hot bed or version, it needs to be re-leveled. ' + str([[errs[0], errs[1],errs[2], errs[3]], self.check_bed_mesh_max_err]))    
            pass
        if self.use_adc:
            self.set_fan_speed('heater_fan', self.fan_heat_max_spd)
        self.gcode.run_script_from_command('BED_MESH_CALIBRATE')

        configfile = self.printer.lookup_object('configfile')
        configfile.set('prtouch default', 'version', PR_VERSION)
        self.gcode.run_script_from_command('CXSAVE_CONFIG')
        pass

    def clear_nozzle(self, hot_min_temp, hot_max_temp, bed_max_temp):
        self.print_msg('CLEAR_NOZZLE', 'Start clear_nozzle(), hot_min_temp=%.2f, hot_max_temp=%.2f, bed_max_temp=%.2f' % (hot_min_temp, hot_max_temp, bed_max_temp))
        min_x, min_y = self.clr_noz_start_x, self.clr_noz_start_y
        # max_x, max_y = self.clr_noz_start_x + self.clr_noz_len_x, self.clr_noz_start_y + self.clr_noz_len_y
        #self.set_bed_temps(temp=bed_max_temp, wait=True)
        #self.gcode.run_script_from_command("M190 S%d" % bed_max_temp)
        ##########yinzhi
        target_temp = bed_max_temp
        currnt_temp = self.heater_bed.last_temp
        logging.info("==121z00===clear_nozzle===target_temp:%d, currnt_temp:%d========" % ( target_temp, currnt_temp ))
        if currnt_temp > target_temp:
            self.set_bed_temps(temp=bed_max_temp, wait=False)
        else:
            self.set_bed_temps(temp=bed_max_temp, wait=True)
        self.set_hot_temps(temp=hot_min_temp, wait=True, err=10)
        self.ck_g28ed()
        mesh = self.bed_mesh.get_mesh()
        self.bed_mesh.set_mesh(None)
        self.set_step_par(load_sys=False)
        random.seed(time.time())  
        cur_pos = self.toolhead.get_position()
        src_pos = [min_x + random.uniform(0, self.clr_noz_len_x), 
                   min_y + random.uniform(0, self.clr_noz_len_y - self.pa_clr_dis_mm - 5), self.bed_max_err, cur_pos[3]]
        end_pos = [src_pos[0], src_pos[1] + self.pa_clr_dis_mm, src_pos[2], src_pos[3]]
        self.set_hot_temps(temp=hot_min_temp, wait=True, err=10)
        self.set_hot_temps(temp=hot_min_temp + 40, wait=False, err=10)

        self.print_msg('CLEAR_NOZZLE', 'Start Src Pos Probe...')
        self.move([src_pos[0], src_pos[1], src_pos[2]], self.rdy_xy_spd)
        src_pos[2] = self.run_step_prtouch(self.g29_down_min_z, 0.1, False, 5, 3, True, self.tri_min_hold, self.tri_max_hold)
        if self.use_adc:
            self.set_fan_speed('heater_fan', self.fan_heat_max_spd)

        self.print_msg('CLEAR_NOZZLE', 'Start End Pos Probe...')
        self.move([end_pos[0], end_pos[1], end_pos[2]], self.rdy_xy_spd)
        if self.use_adc:
            self.set_fan_speed('heater_fan', self.fan_heat_min_spd)
        self.set_fan_speed('fan', 0.0)
        end_pos[2] = self.run_step_prtouch(self.g29_down_min_z, 0.1, False, 5, 3, True, self.tri_min_hold, self.tri_max_hold) 

        self.print_msg('CLEAR_NOZZLE', 'Down And Wait Temp For %.2f...' % hot_max_temp)
        self.move([src_pos[0], src_pos[1], self.bed_max_err], self.rdy_xy_spd)
        self.move([src_pos[0], src_pos[1], src_pos[2] - self.pa_clr_down_mm], self.rdy_z_spd)
        self.set_hot_temps(temp=hot_min_temp + 40, wait=True, err=10) 

        self.print_msg('CLEAR_NOZZLE', 'Start Clear The Noz...')
        self.move(end_pos[:2] + [end_pos[2] + self.pa_clr_down_mm], self.clr_xy_spd)
        self.set_fan_speed('fan', 1.0)

        self.print_msg('CLEAR_NOZZLE', 'Start Cool Down The Noz...')
        self.set_hot_temps(temp=hot_min_temp, wait=True, err=5)

        self.print_msg('CLEAR_NOZZLE', 'Start Finish Clear...')
        self.move([end_pos[0] + self.pa_clr_dis_mm, end_pos[1], end_pos[2] + self.bed_max_err], self.clr_xy_spd)
        self.set_fan_speed('fan', 0.)
        #self.set_bed_temps(temp=bed_max_temp, wait=True, err=5)
        #self.gcode.run_script_from_command("M190 S%d" % bed_max_temp)
        ##########yinzhi
        target_temp = bed_max_temp
        currnt_temp = self.heater_bed.last_temp
        logging.info("==121z11===clear_nozzle===target_temp:%d, currnt_temp:%d========" % ( target_temp, currnt_temp ))
        if currnt_temp > target_temp:
            self.set_bed_temps(temp=bed_max_temp, wait=False)
        else:
            self.set_bed_temps(temp=bed_max_temp, wait=True)
        self.set_step_par(load_sys=True)
        self.bed_mesh.set_mesh(mesh)
        self.print_msg('CLEAR_NOZZLE', '=============vvvv======begin======G28 Z====1124====')
        self.gcode.run_script_from_command('HOME_Z_CLEAR')
        self.gcode.run_script_from_command('G28 Z')
        pass

    def delay_s(self, delay_s):
        toolhead = self.printer.lookup_object("toolhead")
        reactor = self.printer.get_reactor()
        eventtime = reactor.monotonic()
        if not self.printer.is_shutdown():
            toolhead.get_last_move_time()
            eventtime = reactor.pause(eventtime + delay_s)
            pass

    #  quick clear nozzle
    # return True(sucess) False(failure)
    def clear_nozzle_quick(self, hot_min_temp, hot_max_temp, bed_max_temp):
        self.print_msg('CLEAR_NOZZLE_QUICK', 'Start clear_nozzle_quick(), hot_min_temp=%.2f, hot_max_temp=%.2f, bed_max_temp=%.2f' % (hot_min_temp, hot_max_temp, bed_max_temp))
        start_x, start_y = self.clr_noz_start_x, self.clr_noz_start_y
        max_x = self.clr_noz_start_x + self.clr_noz_len_x
        max_y = self.clr_noz_start_y + self.clr_noz_len_y
        #self.set_bed_temps(temp=bed_max_temp, wait=False)
        #self.set_hot_temps(temp=hot_min_temp, wait=False, err=10)
        self.gcode.run_script_from_command('M190 S%d' % (bed_max_temp))
        self.gcode.run_script_from_command('M109 S%d' % (hot_min_temp))
        self.ck_g28ed()
        mesh = self.bed_mesh.get_mesh()
        self.bed_mesh.set_mesh(None)
        self.set_step_par(load_sys=True)
        max_accel = self.toolhead.max_accel 
        max_accel_to_decel = self.toolhead.max_accel_to_decel
        square_corner_velocity = self.toolhead.square_corner_velocity 
        self.toolhead.max_accel = 20000
        self.toolhead.max_accel_to_decel = 10000
        self.toolhead.square_corner_velocity = self.clr_xy_quick_spd

        #mesh = self.bed_mesh.get_mesh()
        #self.bed_mesh.set_mesh(None)
        #self.set_step_par(load_sys=False)
        random.seed(time.time())  
        cur_pos = self.toolhead.get_position()
        src_pos = [start_x ,start_y, self.bed_max_err, cur_pos[3]]
        #end_pos = [max_x , start_y, src_pos[2], src_pos[3]]
        end_pos = [start_x , max_y, src_pos[2], src_pos[3]]
        #self.set_hot_temps(temp=hot_min_temp, wait=True, err=10)
        #self.set_hot_temps(temp=hot_min_temp + 40, wait=False, err=10)         
        self.gcode.run_script_from_command('M109 S%d' % (hot_min_temp + 40))

        self.print_msg('CLEAR_NOZZLE_QUICK', 'Start Src Pos Probe...')
        self.move([src_pos[0], src_pos[1], src_pos[2]+1], self.rdy_xy_spd)
        self.z_set_status = True
        for i in range(3):
            #src_pos[2],self.run_step_prtouch_flag = self.run_step_prtouch(self.g29_down_min_z, 0.1, False, 5, 3, True, self.tri_min_hold, self.tri_max_hold)
            src_pos[2] = self.run_step_prtouch(self.g29_down_min_z, 0.1, False, 5, 3, True, self.tri_min_hold, self.tri_max_hold)
            #if not self.run_step_prtouch_flag:
            #    self.print_msg('ERROR',"FUN:clear_nozzle_quick run_step_prtouch() ERROR")
            #    return False
            if src_pos[2] <= self.min_z:
                self.nozzle_clear_z_out_of_range = True
                self.print_msg('WHY DEBUG',"nozzle clear src_pos_z:{} less than z_min:{},resetflag:{} z level and prtouch z again!".format(src_pos[2],self.min_z,self.nozzle_clear_z_out_of_range))
                continue
            break
        if self.use_adc:
                self.set_fan_speed('heater_fan', self.fan_heat_max_spd)
        self.gcode.respond_info("[CLEAR_NOZZLE_QUICK] src_pos[2]:{}".format(src_pos[2]))
        self.print_msg('CLEAR_NOZZLE_QUICK', 'Start End Pos Probe...')
        self.move([end_pos[0], end_pos[1], end_pos[2]+1], self.rdy_xy_spd)
        if self.use_adc:
            self.set_fan_speed('heater_fan', self.fan_heat_min_spd)
        self.set_fan_speed('fan', 0.0)

        for i in range(3):
            #end_pos[2],self.run_step_prtouch_flag = self.run_step_prtouch(self.g29_down_min_z, 0.1, False, 5, 3, True, self.tri_min_hold, self.tri_max_hold)
            end_pos[2] = self.run_step_prtouch(self.g29_down_min_z, 0.1, False, 5, 3, True, self.tri_min_hold, self.tri_max_hold)
            #if not self.run_step_prtouch_flag:
            #    self.print_msg('ERROR',"FUN:clear_nozzle_quick run_step_prtouch() ERROR")
            #    return False
            if end_pos[2] <= self.min_z:
                self.nozzle_clear_z_out_of_range = True
                self.print_msg('WHY DEBUG',"nozzle clear end_pos_z:{} less than z_min:{},resetflag:{} z level and prtouch z again!".format(end_pos[2],self.min_z,self.nozzle_clear_z_out_of_range))
                continue
            break
        self.z_set_status = False
        
        self.gcode.respond_info("[CLEAR_NOZZLE_QUICK] end_pos[2]:{}".format(end_pos[2]))

        self.print_msg('CLEAR_NOZZLE_QUICK', '===move to start position======src_pos[2]:%f, end_pos[2]:%f========' % (src_pos[2], end_pos[2]))
        #if end_pos[2] > 1.6 and src_pos[2] > 1.0:
        if end_pos[2] > 1.6 and src_pos[2] > 1.6:
            self.move([end_pos[0], end_pos[1], end_pos[2] - 0.2], self.rdy_xy_spd)
            #self.set_hot_temps(temp=hot_max_temp, wait=True, err=10)
            self.set_hot_temps(temp=hot_min_temp + 40, wait=True, err=10)

            react_dis = self.clr_quick_react_dis
            random_y = random.uniform(-1,0.5)
            random_x = random.uniform(-1,0.5)
            self.move([end_pos[0], end_pos[1], end_pos[2] + 1], self.rdy_xy_spd)
            #self.move([end_pos[0] - react_dis, end_pos[1] + random_y, end_pos[2] + 1], self.clr_xy_quick_spd)
            #self.move([end_pos[0] - react_dis, end_pos[1] + random_y, end_pos[2] - self.clr_quick_high], self.rdy_z_spd)
            self.move([end_pos[0] + random_x, end_pos[1] - react_dis, end_pos[2] + 1], self.clr_xy_quick_spd)
            self.move([end_pos[0] + random_x, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.rdy_z_spd)

            self.print_msg('CLEAR_NOZZLE_QUICK', 'Start Clear The Noz... 1')
        
            for i in range(self.clr_quick_times):
                #self.move([src_pos[0] + react_dis, src_pos[1] + random_y, src_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                #self.move([end_pos[0] - react_dis, end_pos[1] + random_y, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                self.move([src_pos[0] + random_x, src_pos[1] + react_dis, src_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                self.move([end_pos[0] + random_x, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)                
                if i%2 == 1:
                    #self.move([end_pos[0] - react_dis, end_pos[1] + random_y - 0.5, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.move([end_pos[0] + random_x - 0.5, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.gcode.run_script_from_command('G4 P200')
                    self.gcode.run_script_from_command('M400')
                else :
                    #self.move([end_pos[0] - react_dis, end_pos[1] + random_y +0.5, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.move([end_pos[0] + random_x +0.5, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.gcode.run_script_from_command('G4 P200')

            self.move([end_pos[0], end_pos[1], end_pos[2] ], self.rdy_xy_spd)
            self.move([end_pos[0], end_pos[1], end_pos[2] - 0.2], self.rdy_xy_spd)

            #self.set_fan_speed('fan', 1.0)
            self.set_hot_temps(temp=hot_min_temp + 40, wait=True, err=5)
            self.print_msg('CLEAR_NOZZLE_QUICK', 'Start Cool Down The Noz...')

            self.print_msg('CLEAR_NOZZLE_QUICK', 'Start Clear The Noz... 2')
            self.move([end_pos[0], end_pos[1], end_pos[2] + 1], self.rdy_xy_spd)
            #self.move([end_pos[0] - react_dis, end_pos[1] + random_y, end_pos[2] + 1], self.clr_xy_quick_spd)
            #self.move([end_pos[0] - react_dis, end_pos[1] + random_y, end_pos[2] - self.clr_quick_high], self.rdy_z_spd)
            self.move([end_pos[0] + random_x, end_pos[1] - react_dis, end_pos[2] + 1], self.clr_xy_quick_spd)
            self.move([end_pos[0] + random_x, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.rdy_z_spd)
            for a in range(3):
                #self.move([src_pos[0] + react_dis, src_pos[1] + random_y, src_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                #self.move([end_pos[0] - react_dis, end_pos[1] + random_y ,end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                self.move([src_pos[0] + random_x, src_pos[1] + react_dis, src_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                self.move([end_pos[0] + random_x, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)                
                if i%2 == 1:
                    #self.move([end_pos[0] - react_dis, end_pos[1] + random_y - 0.5, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.move([end_pos[0] + random_x - 0.5, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.gcode.run_script_from_command('G4 P200')
                    self.gcode.run_script_from_command('M400')
                else :
                    #self.move([end_pos[0] - react_dis, end_pos[1] + random_y + 0.5, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.move([end_pos[0] + random_x + 0.5, end_pos[1] - react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
                    self.gcode.run_script_from_command('G4 P200')

            #self.move([end_pos[0]- react_dis, end_pos[1] + random_y, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
            #self.move([end_pos[0]- react_dis, end_pos[1] + random_y - 4, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd)
            #self.move([src_pos[0] + react_dis, src_pos[1] + random_y - 4, 5], 600)
            self.move([end_pos[0]+ random_x, end_pos[1]- react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd, False)
            self.move([end_pos[0]+ random_x, end_pos[1]- react_dis, end_pos[2] - self.clr_quick_high], self.clr_xy_quick_spd)
            #self.move([src_pos[0]+ random_x, src_pos[1]+ react_dis, 5], 600)
            ####guojin need change
            self.move([src_pos[0]+ random_x, src_pos[1]+ react_dis + 20, -0.5], 600)

            self.set_fan_speed('fan', 1.0)
            #self.set_hot_temps(temp=hot_min_temp + 40, wait=True, err=5)
            self.gcode.run_script_from_command('M109 S140')
            self.set_fan_speed('fan', 0.)
            #self.set_bed_temps(temp=bed_max_temp, wait=True, err=5)
            #self.gcode.run_script_from_command("M190 S%d" % bed_max_temp)
            ##########yinzhi
            target_temp = bed_max_temp
            currnt_temp = self.heater_bed.last_temp
            logging.info("==121z22===clear_nozzle===target_temp:%d, currnt_temp:%d========" % ( target_temp, currnt_temp ))
            if currnt_temp > target_temp:
                self.set_bed_temps(temp=bed_max_temp, wait=False)
            else:
                self.set_bed_temps(temp=bed_max_temp, wait=True)
            ####guojin need change
            self.move([src_pos[0]+ random_x, src_pos[1]+ react_dis + 20, 5], 600)

            self.toolhead.square_corner_velocity = square_corner_velocity
            self.toolhead.max_accel = max_accel
            self.toolhead.max_accel_to_decel = max_accel_to_decel
            self.bed_mesh.set_mesh(mesh)
        else:
            #普通擦嘴
            self.print_msg('CLEAR_NOZZLE_QUICK', '=============normal clear nozzle!!!===============')
            min_x, min_y = self.clr_noz_start_x, self.clr_noz_start_y
            self.set_step_par(load_sys=False)
            random.seed(time.time())
            #src_pos = [min_x + random.uniform(0, self.clr_noz_len_x - self.pa_clr_dis_mm - 5), 
            #         min_y + random.uniform(0, self.clr_noz_len_y), src_pos[2], src_pos[3]]
            #end_pos = [src_pos[0] + self.pa_clr_dis_mm, src_pos[1], end_pos[2], end_pos[3]]
            src_pos = [min_x + random.uniform(0, self.clr_noz_len_x), 
                      min_y + random.uniform(0, self.clr_noz_len_y - self.pa_clr_dis_mm - 5), src_pos[2], src_pos[3]]
            end_pos = [src_pos[0], src_pos[1] + self.pa_clr_dis_mm, end_pos[2], end_pos[3]]

            self.print_msg('CLEAR_NOZZLE', 'Down And Wait Temp For %.2f...' % hot_max_temp)
            self.move([src_pos[0], src_pos[1], self.bed_max_err], self.rdy_xy_spd)
            self.move([src_pos[0], src_pos[1], src_pos[2] - self.pa_clr_down_mm], self.rdy_z_spd)
            #self.set_hot_temps(temp=hot_max_temp, wait=True, err=10)
            self.set_hot_temps(temp=hot_min_temp + 40, wait=True, err=10) 
             
            self.print_msg('CLEAR_NOZZLE', 'Start Clear The Noz...')
            self.move(end_pos[:2] + [end_pos[2] + self.pa_clr_down_mm], self.clr_xy_spd)
            #self.set_fan_speed('fan', 1.0)
             
            self.print_msg('CLEAR_NOZZLE', 'Start Cool Down The Noz...')
            self.set_hot_temps(temp=hot_min_temp + 40, wait=True, err=5)
             
            self.print_msg('CLEAR_NOZZLE', 'Start Finish Clear...')
            #self.move([end_pos[0] + self.pa_clr_dis_mm, end_pos[1], end_pos[2] + self.bed_max_err], self.clr_xy_spd)
            ####guojin need change
            #self.move([end_pos[0], end_pos[1] + self.pa_clr_dis_mm, end_pos[2] + self.bed_max_err], self.clr_xy_spd)
            self.move([end_pos[0], end_pos[1] + self.pa_clr_dis_mm, -0.5], 600)

            self.set_fan_speed('fan', 1.0)
            self.gcode.run_script_from_command('M109 S140')
            self.set_fan_speed('fan', 0.)
            #self.set_bed_temps(temp=bed_max_temp, wait=True, err=5)
            #self.gcode.run_script_from_command("M190 S%d" % bed_max_temp)
            ##########yinzhi
            target_temp = bed_max_temp
            currnt_temp = self.heater_bed.last_temp
            logging.info("==121z33===clear_nozzle===target_temp:%d, currnt_temp:%d========" % ( target_temp, currnt_temp ))
            if currnt_temp > target_temp:
                self.set_bed_temps(temp=bed_max_temp, wait=False)
            else:
                self.set_bed_temps(temp=bed_max_temp, wait=True)
            ####guojin need change
            self.move([end_pos[0], end_pos[1] + self.pa_clr_dis_mm, 5.0], 600)

            self.set_step_par(load_sys=True)
            self.bed_mesh.set_mesh(mesh)
        self.print_msg('CLEAR_NOZZLE_QUICK', '=======quick======vvvv======begin======G28 Z====1124====')
        #self.gcode.run_script_from_command('M190 S%d' % (self.bed_temp))
        sleep_count = 20
        while sleep_count > 0:
            self.delay_s(1.0)
            sleep_count = sleep_count - 1
        self.gcode.run_script_from_command('HOME_Z_CLEAR')
        self.gcode.run_script_from_command('G28 Z')
        return True

    def run_G28_Z(self, accurate=True):
        self.print_msg('RUN_G28_Z', 'Start run_G28_Z()...')
        self.enable_steps()
        self.get_mm_per_step()
        self.g29_cnt = 0
        self.shake_cnt = 2
        self.jump_probe_ready = False
        self.toolhead.wait_moves()
        if not self.bed_mesh.get_mesh() and self.bed_mesh.pmgr.profiles.get('default', None):
            self.gcode.run_script_from_command('BED_MESH_PROFILE LOAD=\"default\"')
        mesh = self.bed_mesh.get_mesh()
        self.bed_mesh.set_mesh(None)   
        self.set_step_par(load_sys=False)
        now_pos = self.toolhead.get_position()    
        self.toolhead.set_position(now_pos[:2] + [0, now_pos[3]], homing_axes=[2])
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max        
        now_pos = [min_x + (max_x - min_x) / 2, min_y + (max_y - min_y) / 2, now_pos[2], now_pos[3]]
        # 1. Check hot temp
        target_temp = self.heater_hot.target_temp
        if self.g28_wait_cool_down and self.heater_hot.smoothed_temp > (self.hot_min_temp + 5):
            self.print_msg('DEBUG', 'G28_Z: Wait for Nozzle to cool down[%.2f -> %.2f]...' % (target_temp, self.hot_min_temp))
            self.set_fan_speed('fan', 1.0)
            self.set_hot_temps(temp=self.hot_min_temp, wait=True, err=5) 
            self.set_fan_speed('fan', 0.0)
        # 2. First probe z
        random.seed(int(time.time()))
        now_pos0 = [now_pos[0] + (1 if (int(time.time() * 1000) % 2 == 0) else -1) * random.uniform(4, 8),
                    now_pos[1] + (1 if (int(time.time() * 100) % 2 == 0) else -1) * random.uniform(4, 8), 0, now_pos[3]]
        now_pos1 = [now_pos[0] + random.uniform(-1.0, +1.0), now_pos[1] + random.uniform(-1.0, +1.0), self.best_above_z * 2, now_pos[3]] 
        if self.use_adc:
            self.set_fan_speed('heater_fan', self.fan_heat_min_spd)
        self.set_fan_speed('fan', 0.0)
        self.move(now_pos0, self.rdy_xy_spd / 5)
        self.env_self_check()
        out_mms, lev_z = [], 0
        old_tri_z_spd = self.tri_z_down_spd
        old_best_above_z = self.best_above_z
        for i in range(20):
            self.enable_steps()
            self.print_msg('RUN_G28_Z', 'Start Coarse Probe, Test Index=%d...' % i)
            self.step_res, self.pres_res = [], []
            params = self.deal_avgs_prtouch_cmd.send([self.pres_oid, 8])
            self.print_msg('AVGS_RESAULT', str(params))
            step_cnt_down, step_us_down, acc_ctl_cnt = self.get_step_cnts(self.max_z * 1.2, self.tri_z_down_spd * (1.2 if self.use_adc else 2.0))
            self.start_pres_prtouch_cmd.send([self.pres_oid, 0, self.tri_acq_ms, self.tri_send_ms, self.tri_need_cnt, 
                                              int(self.tri_hftr_cut*1000),  int(self.tri_lftr_k1 * 1000) if self.use_adc else int(self.tri_lftr_k1 * 1000 * 0.85), 
                                              self.tri_min_hold if self.use_adc else int(self.tri_min_hold * 2), self.tri_max_hold if self.use_adc else int(self.tri_max_hold * 2)])
            self.start_step_prtouch_cmd.send([self.step_oid, 0, self.tri_send_ms, step_cnt_down, step_us_down, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
            t_last = time.time()
            while (time.time() - t_last < (self.max_z * 2.0) / (self.tri_z_down_spd * 1.2)) and (len(self.step_res) != MAX_BUF_LEN or len(self.pres_res) != MAX_BUF_LEN):
                self.delay_s(0.010)
            self.start_step_prtouch_cmd.send([self.step_oid, 0, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
            self.start_pres_prtouch_cmd.send([self.pres_oid, 0, 0, 0, 0, 0, 0, 0, 0])
            self.ck_and_manual_get_step()
            
            if len(self.pres_res) == 0:
                self.gcode.run_script_from_command('FORCE_MOVE STEPPER=stepper_z DISTANCE=-1 VELOCITY=5')
                self.gcode.run_script_from_command('FORCE_MOVE STEPPER=stepper_z DISTANCE=1 VELOCITY=5')

            out_mm = (self.toolhead.get_position()[2] - (step_cnt_down - self.step_res[-1]['step']) * self.mm_per_step) \
                    if len(self.pres_res) != MAX_BUF_LEN else self.cal_tri_data(step_cnt_down, self.toolhead.get_position()[2], self.step_res, self.pres_res)               

            self.toolhead.set_position(now_pos0[:2] + [0, now_pos0[3]], homing_axes=[2])
            self.move(now_pos0[:2] + [self.best_above_z * 2, now_pos0[3]], self.tri_z_up_spd * (1.2 if self.use_adc else 2.0))
            out_mms.append(math.fabs(out_mm))
            if len(out_mms) > 3:
                del out_mms[0]
            _out_mms = [m for m in out_mms]
            _out_mms.sort()
            self.print_ary('G28_FIRST_MMS', _out_mms, len(_out_mms), 3)
            if len(_out_mms) == 3 and (_out_mms[0] + _out_mms[1] < 2.0):
                break
            if i == 9:
                self.print_msg('RUN_G28_Z', 'Out of 5, shake motor...')
                self.tri_z_down_spd *= 0.40
                self.best_above_z *= 2
                self.shake_motor(self.shake_cnt)
            self.ck_and_raise_error(i == 19, PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT)
        if not accurate:
            return    
        # 3. Normal probe z    
        self.tri_z_down_spd = self.tri_z_fine_spd
        self.best_above_z = old_best_above_z
        
        for i in range(3):
            self.print_msg('RUN_G28_Z', 'Start Precision Probe...')
            self.move(self.toolhead.get_position()[:2] + [now_pos1[2]], self.rdy_z_spd)
            self.move(now_pos1, self.rdy_xy_spd / 5)
            self.shake_motor(self.shake_cnt)
            res_z = self.run_step_prtouch(self.max_z * 1.2, self.probe_min_3err, False, 5, 2, True)
            self.toolhead.set_position(now_pos1[:2] + [self.toolhead.get_position()[2] - res_z, now_pos[3]], homing_axes=[2])
            self.print_msg('RUN_G28_Z', 'Start Result Check Probe...')
            self.move(now_pos1[:2] + [self.bed_max_err, now_pos[3]], self.rdy_z_spd)
            ck_z = self.run_step_prtouch(self.max_z * 1.2, self.probe_min_3err, False, 3, 2, True)
            if math.fabs(ck_z) > 1.0:
                self.tri_z_down_spd *= 0.9
                self.ck_and_raise_error(i == 2, PR_ERR_CODE_G28_Z_DETECTION_ERROR)
                continue
            break
        self.tri_z_down_spd = old_tri_z_spd

        # 4. Set hot temp to old target
        if self.g28_wait_cool_down:
            self.print_msg('DEBUG', 'G28_Z: Wait for Nozzle to recovery[%.2f -> %.2f]...' % (self.hot_min_temp, target_temp))
            self.set_hot_temps(temp=target_temp, wait=True if target_temp > self.hot_min_temp else False, err=5)
        if self.use_adc:
            self.set_fan_speed('heater_fan', self.fan_heat_max_spd)
        self.set_step_par(load_sys=True)
        self.bed_mesh.set_mesh(mesh)   
        pass


    def run_re_g29s(self, last_point):
        self.print_msg('RUN_RE_G29S', 'Start run_re_g29s()...')        

        x_cnt = self.bed_mesh.bmc.mesh_config['x_count']
        y_cnt = self.bed_mesh.bmc.mesh_config['y_count']
        min_x, min_y = self.bed_mesh.bmc.mesh_min
        max_x, max_y = self.bed_mesh.bmc.mesh_max
        home_x = min_x + (max_x - min_x) / 2
        home_y = min_y + (max_y - min_y) / 2

        res1 = self.bed_mesh.bmc.probe_helper.results
        res1.append(last_point)

        now_pos = self.toolhead.get_position()
        self.best_above_z *= 2
        self.rdy_z_spd *= 0.75
        self.tri_z_down_spd *= 0.75
        self.tri_z_up_spd *= 0.75
        self.low_spd_nul *= 2
        self.run_max_velocity = int(self.run_max_velocity / 2)
        self.run_max_accel = int(self.run_max_accel / 2)
        self.run_max_z_velocity = int(self.run_max_z_velocity / 2)
        self.run_max_z_accel = int(self.run_max_z_accel / 2)

        self.move(now_pos[:2] + [50, now_pos[3]], self.rdy_z_spd)

        self.run_G28_Z(True)
        self.probe_ready()
        for i in range(len(res1)):
            self.print_msg('RUN_RE_G29S_ONE', 'Re Probe = ' + str(res1[i]))   
            if i % x_cnt == 0:
                self.shake_motor(self.shake_cnt / 4)
            self.run_to_next(res1[i], True)
            res1[i][2] = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, True, 5, 3, True)

        self.print_msg('RUN_RE_G29S', 'Start Step Lost Check...')
        self.move([home_x, home_y, self.get_best_rdy_z(home_x, home_y, self.rdy_pos) + self.best_above_z], self.rdy_xy_spd)
        res_z = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, True, 5, 3, True)
        self.print_msg('RUN_RE_G29S', 'Step Lost Check, need=0, tri=%.2f' % res_z) 
        res_z = 10
        if math.fabs(res_z) > self.lost_step_dis and self.lost_step_dis > 0:
            self.run_G28_Z(True)
            self.probe_ready()
            for i in range(len(res1)):
                self.print_msg('RUN_RE_G29S_TWO', 'Re Probe = ' + str(res1[i]))   
                if i % x_cnt == 0:
                    self.shake_motor(self.shake_cnt / 4)
                now_pos = self.toolhead.get_position()
                self.move(now_pos[:2] + [5], self.rdy_z_spd)
                self.move([home_x, home_y, 5], self.rdy_xy_spd)
                res_z = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, False, 5, 5, True)
                now_pos = self.toolhead.get_position()
                self.toolhead.set_position(now_pos[:2] + [now_pos[2] - res_z, now_pos[3]], homing_axes=[2])
                self.run_to_next(res1[i], True)
                res1[i][2] = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, True, 5, 3, True)
            self.run_G28_Z()
        # self.ck_and_raise_error(math.fabs(res_z) > self.lost_step_dis and self.lost_step_dis > 0, PR_ERR_CODE_HAVE_LOST_STEP)

        self.best_above_z = int(self.best_above_z / 2)
        self.rdy_z_spd /= 0.75
        self.tri_z_down_spd /= 0.75
        self.tri_z_up_spd /= 0.75
        self.low_spd_nul = int(self.low_spd_nul / 2)
        self.run_max_velocity = int(self.run_max_velocity * 2)
        self.run_max_accel = int(self.run_max_accel * 2)
        self.run_max_z_velocity = int(self.run_max_z_velocity * 2)
        self.run_max_z_accel = int(self.run_max_z_accel * 2)

        last_z = res1[-1][2]
        del res1[-1]
        return last_z

    def run_G29_Z(self):
        self.print_msg('RUN_G29_Z', 'Start run_G29_Z()...')
        self.set_step_par(load_sys=False)
        x_cnt = self.bed_mesh.bmc.mesh_config['x_count'] 
        y_cnt = self.bed_mesh.bmc.mesh_config['y_count'] 
        self.toolhead.wait_moves()    
        now_pos = self.toolhead.get_position()
        if (int(self.g29_cnt) % int(x_cnt)) == 0:
            self.shake_motor(self.shake_cnt / 4)
        self.print_msg('RUN_G29_Z', 'g29_cnt=%d, x=%.2f, y=%.2f, z=%.2f' % (self.g29_cnt, now_pos[0], now_pos[1], now_pos[2]))
        if self.g29_cnt == 0:
            if self.use_adc:
                self.set_fan_speed('heater_fan', self.fan_heat_min_spd)
            self.set_fan_speed('fan', 0.0)
            if self.probe_ready():
                self.run_to_next(now_pos, True)
                self.shake_motor(self.shake_cnt / 4)
        
        self.g29_cnt += 1
        
        now_pos[2] = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, True, 5, 3, True)
        
        if self.g29_cnt == x_cnt * y_cnt:
            self.g29_cnt = 0
            min_x, min_y = self.bed_mesh.bmc.mesh_min
            max_x, max_y = self.bed_mesh.bmc.mesh_max
            home_x = min_x + (max_x - min_x) / 2
            home_y = min_y + (max_y - min_y) / 2
            self.print_msg('RUN_G29_Z', 'Start Step Lost Check...')
            self.move([home_x, home_y, self.get_best_rdy_z(home_x, home_y, self.rdy_pos) + self.best_above_z], self.rdy_xy_spd)
            res_z = self.run_step_prtouch(self.g29_down_min_z, self.probe_min_3err, True, 5, 3, True)
            self.print_msg('RUN_G29_Z', 'Step Lost Check, need=0, tri=%.2f' % res_z) 
            if math.fabs(res_z) > self.lost_step_dis and self.lost_step_dis > 0:
                self.ck_and_raise_error(not self.auto_reg29_after_lost_step, PR_ERR_CODE_HAVE_LOST_STEP)
                now_pos[2] = self.run_re_g29s(now_pos)
            self.bed_mesh_post_proc(now_pos)
            self.move(self.toolhead.get_position()[:2] + [10], self.rdy_z_spd)
            self.move([home_x, home_y, 10], self.rdy_xy_spd)
            if self.use_adc:
                self.set_fan_speed('heater_fan', self.fan_heat_max_spd)
        self.set_step_par(load_sys=True)
        return now_pos

    cmd_READ_PRES_help = "Read The Press Vals."
    def cmd_READ_PRES(self, gcmd):
        self.print_msg('VERSION', 'ARM(PRTH)=%s, MCU(PRES)=%s, MCU(STEP)=%s' % (self.ver_prth, self.ver_pres, self.ver_step))
        self.pres_res = []
        read_cnt = gcmd.get_int('C', 1)
        self.read_pres_prtouch_cmd.send([self.pres_oid, self.tri_acq_ms, read_cnt])
        start_tick_s = time.time()
        while ((time.time() - start_tick_s) < (1.5 * (self.tri_acq_ms / 1000.) * read_cnt)) and len(self.pres_res) < read_cnt:
            self.delay_s(0.010)
        pnt_vals = [[], [], [], []]
        pnt_tick = []
        for i in range(len(self.pres_res)):
            pnt_tick.append(self.pres_res[i]['tick'] / 10000.)
            for j in range(self.pres_cnt):
                pnt_vals[j].append(self.pres_res[i]['ch%d' % j])

        self.print_ary('READ_PRES_TICKS', pnt_tick, len(pnt_tick), 3, True)        
        for i in range(self.pres_cnt):
            self.print_ary('READ_PRES_CH%d' % i, pnt_vals[i], len(pnt_vals[i]), 0, True)    
        pass

    cmd_TEST_SWAP_help = "Test The Swap Pin."
    def cmd_TEST_SWAP(self, gcmd):
        self.write_swap_prtouch_cmd.send([self.pres_oid, 0])
        params0 = self.read_swap_prtouch_cmd.send([self.step_oid])

        self.write_swap_prtouch_cmd.send([self.pres_oid, 1])
        params1 = self.read_swap_prtouch_cmd.send([self.step_oid])       
        if not params0 or not params1 or params0['sta'] != 0 or params1['sta'] != 1:
            self.print_msg('SWAP_TEST', '!!!Swap Test ERROR!!!', True)
        else:
            self.print_msg('SWAP_TEST', '---Swap Test Success---', True)
        pass 

    cmd_DEAL_AVGS_help = "Read And Cal The Avgs."
    def cmd_DEAL_AVGS(self, gcmd):
        read_cnt = gcmd.get_int('C', 8)
        params = self.deal_avgs_prtouch_cmd.send([self.pres_oid, read_cnt])
        self.print_msg('AVGS_RESAULT', str(params), True)
        pass

    cmd_NOZZLE_CLEAR_help = "Clear the nozzle on bed."
    def cmd_NOZZLE_CLEAR(self, gcmd):
        hot_min_temp = gcmd.get_float('HOT_MIN_TEMP', self.hot_min_temp)
        hot_max_temp = gcmd.get_float('HOT_MAX_TEMP', self.hot_max_temp)
        bed_max_temp = gcmd.get_float('BED_MAX_TEMP', self.bed_max_temp)
        logging.info("==vvcc00===cmd_NOZZLE_CLEAR====bed_temp:%d, hot_min_temp:%d, hot_max_temp:%d==========" % (bed_max_temp, hot_min_temp, hot_max_temp))
        bed_max_temp = self.bed_temp
        logging.info("==vvcc11===cmd_NOZZLE_CLEAR====bed_temp:%d==========" % (bed_max_temp))
        self.gcode.run_script_from_command('PRINT_FLAG_SET')
        if self.clr_noz_quick:
            self.clear_nozzle_quick(hot_min_temp, hot_max_temp, bed_max_temp)
        else :
            self.clear_nozzle(hot_min_temp, hot_max_temp, bed_max_temp)
        self.gcode.run_script_from_command('PRINT_FLAG_CLEAR')

    def change_bed_default_temp(self, temp):
        self.bed_temp = temp

    cmd_CHECK_BED_MESH_help = "Check the bed mesh."
    def cmd_CHECK_BED_MESH(self, gcmd):
        self.check_bed_mesh(gcmd.get_int('AUTO_G29', 0) > 0)
        pass

    cmd_START_STEP_PRTOUCH_help = "Start the step prtouch."
    def cmd_START_STEP_PRTOUCH(self, gcmd):
        self.enable_steps()
        self.get_mm_per_step()
        run_dir = gcmd.get_int('DIR', 0)
        run_spd = gcmd.get_float('SPD', 10)
        run_dis = gcmd.get_float('DIS', 10)
        self.step_res = []
        step_cnt, step_us, acc_ctl_cnt = self.get_step_cnts(run_dis, run_spd)
        self.start_step_prtouch_cmd.send([self.step_oid, run_dir, self.tri_send_ms, step_cnt, step_us, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
        t_last = time.time()
        while (time.time() - t_last < (run_dis / run_spd + 5)) and (len(self.step_res) != MAX_BUF_LEN):
            self.delay_s(0.010)
        self.start_step_prtouch_cmd.send([self.step_oid, 0, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
        self.ck_and_raise_error(len(self.step_res) != MAX_BUF_LEN, PR_ERR_CODE_STEP_LOST_RUN_DATA, [len(self.step_res)])
        pass

    cmd_PRTOUCH_READY_help = "Test the ready point."
    def cmd_PRTOUCH_READY(self, gcmd):
        self.probe_ready()
        pass

    cmd_SAFE_MOVE_Z_help = "Safe move z"  
    def cmd_SAFE_MOVE_Z(self, gcmd):
        run_sta = gcmd.get_int('STA', 0)
        run_dis = gcmd.get_float('DIS', +10)        
        run_spd = gcmd.get_float('SPD', 5.0)
        run_rdo = gcmd.get_float('RDO', 1.0)
        self.safe_move_z(run_sta, run_dis, run_spd, run_rdo)
        pass

    cmd_COARSE_HOME_Z_help = "Coarse home z"  
    def cmd_COARSE_HOME_Z(self, gcmd):
        self.run_G28_Z(True)
        pass

    cmd_SAFE_DOWN_Z_help = "Safe down z before G28"
    def cmd_SAFE_DOWN_Z(self, gcmd):
        self.get_mm_per_step()
        self.enable_steps()
        down_dis = gcmd.get_float('DOWN_DIS', 5)   
        up_dis = gcmd.get_float('UP_DIS', 0)
        
        if down_dis != 0:
            if self.safe_z_dead_dis != 0 and down_dis > self.safe_z_dead_dis + 1:
                self.step_res, self.pres_res = [], []
                step_cnt_down, step_us_down, acc_ctl_cnt = self.get_step_cnts(self.safe_z_dead_dis, self.tri_z_down_spd)
                self.start_step_prtouch_cmd.send([self.step_oid, 1, self.tri_send_ms, step_cnt_down, step_us_down, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
                t_last = time.time()
                while ((time.time() - t_last) < ((self.safe_z_dead_dis / 1.0) + 10)) and (len(self.step_res) != MAX_BUF_LEN):
                    self.delay_s(0.010)
                self.start_step_prtouch_cmd.send([self.step_oid, 1, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
                self.ck_and_manual_get_step()
                # self.ck_and_raise_error(len(self.step_res) != MAX_BUF_LEN, PR_ERR_CODE_STEP_LOST_RUN_DATA, [MAX_BUF_LEN, len(self.step_res)])
                down_dis -= self.safe_z_dead_dis             
            self.step_res, self.pres_res = [], []
            params = self.deal_avgs_prtouch_cmd.send([self.pres_oid, 8])
            self.print_msg('AVGS_RESAULT', str(params))
            step_cnt_down, step_us_down, acc_ctl_cnt = self.get_step_cnts(down_dis, self.tri_z_down_spd)
            self.start_pres_prtouch_cmd.send([self.pres_oid, 1, self.tri_acq_ms, self.tri_send_ms, self.tri_need_cnt, 
                                              int(self.tri_hftr_cut * 1000), int(self.tri_lftr_k1 * 1000),
                                              self.tri_min_hold if self.use_adc else (self.tri_min_hold * 2), self.tri_max_hold if self.use_adc else (self.tri_max_hold * 2)])
            self.start_step_prtouch_cmd.send([self.step_oid, 1, self.tri_send_ms, step_cnt_down, step_us_down, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
            t_last = time.time()
            while ((time.time() - t_last) < ((down_dis / self.tri_z_down_spd) + 10)) and (len(self.step_res) != MAX_BUF_LEN):
                self.delay_s(0.010)
            self.start_step_prtouch_cmd.send([self.step_oid, 1, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
            self.start_pres_prtouch_cmd.send([self.pres_oid, 1, 0, 0, 0, 0, 0, 0, 0])
            self.print_res('cmd_SAFE_DOWN_Z')     
            self.ck_and_manual_get_step()       
            # self.ck_and_raise_error(len(self.step_res) != MAX_BUF_LEN, PR_ERR_CODE_STEP_LOST_RUN_DATA, [MAX_BUF_LEN, len(self.step_res)])

        if up_dis != 0:
            if self.safe_z_dead_dis != 0 and up_dis > self.safe_z_dead_dis + 1:
                self.step_res, self.pres_res = [], []
                step_cnt_up, step_us_up, acc_ctl_cnt = self.get_step_cnts(self.safe_z_dead_dis, self.tri_z_down_spd)
                self.start_step_prtouch_cmd.send([self.step_oid, 0, self.tri_send_ms, step_cnt_up, step_us_up, 0, self.low_spd_nul, self.send_step_duty, 0])
                t_last = time.time()
                while ((time.time() - t_last) < ((self.safe_z_dead_dis / 1.0) + 10)) and (len(self.step_res) != MAX_BUF_LEN):
                    self.delay_s(0.010)
                self.start_step_prtouch_cmd.send([self.step_oid, 0, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
                self.ck_and_manual_get_step()
                # self.ck_and_raise_error(len(self.step_res) != MAX_BUF_LEN, PR_ERR_CODE_STEP_LOST_RUN_DATA, [MAX_BUF_LEN, len(self.step_res)])
                up_dis -= self.safe_z_dead_dis 
            self.step_res, self.pres_res = [], []
            params = self.deal_avgs_prtouch_cmd.send([self.pres_oid, 8])
            self.print_msg('AVGS_RESAULT', str(params))
            step_cnt_up, step_us_up, acc_ctl_cnt = self.get_step_cnts(up_dis, self.tri_z_down_spd)
            self.start_pres_prtouch_cmd.send([self.pres_oid, 0, self.tri_acq_ms, self.tri_send_ms, self.tri_need_cnt, 
                                              int(self.tri_hftr_cut * 1000), int(self.tri_lftr_k1 * 1000),
                                              self.tri_min_hold if self.use_adc else (self.tri_min_hold * 2), self.tri_max_hold if self.use_adc else (self.tri_max_hold * 2)])
            self.start_step_prtouch_cmd.send([self.step_oid, 0, self.tri_send_ms, step_cnt_up, step_us_up, acc_ctl_cnt, self.low_spd_nul, self.send_step_duty, 0])
            t_last = time.time()
            while ((time.time() - t_last) < ((up_dis / self.tri_z_down_spd) + 10)) and (len(self.step_res) != MAX_BUF_LEN):
                self.delay_s(0.010)
            self.start_step_prtouch_cmd.send([self.step_oid, 0, 0, 0, 0, 0, self.low_spd_nul, self.send_step_duty, 0])
            self.start_pres_prtouch_cmd.send([self.pres_oid, 0, 0, 0, 0, 0, 0, 0, 0])
            self.ck_and_manual_get_step()
            # self.ck_and_raise_error(len(self.step_res) != MAX_BUF_LEN, PR_ERR_CODE_STEP_LOST_RUN_DATA, [MAX_BUF_LEN, len(self.step_res)])
        pass

    cmd_TRIG_TEST_help = "Test The Tri is Normal"
    def cmd_TRIG_TEST(self, gcmd):  
        self.enable_steps()          
        self.get_mm_per_step()
        run_cnt = gcmd.get_int('C', 1)
        self.run_step_prtouch(20, 0, False, run_cnt, run_cnt, True) # (self.max_z*1.2, 0, False, run_cnt, run_cnt, True)
        pass

    cmd_SELF_CHECK_PRTOUCH_help = "Self check the pres."
    def cmd_SELF_CHECK_PRTOUCH(self, gcmd):
        self.env_self_check(force=True)
        pass

    cmd_TEST_PRTH_help = "For Debug Cmd"
    def cmd_TEST_PRTH(self, gcmd):
        # self.env_self_check(force=True)
        # self.print_msg('%f' % self.noz_ex_com)
        # zero_z = gcmd.get_float('Z', 0)
        # self.run_gap_prtouch(zero_z)
        # self.shake_motor(self.shake_cnt)
        # spd = gcmd.get_float('S', 0)
        # self.set_fan_speed('heater_fan', spd)
        # self.set_fan_speed('fan', 1.0) 
        # read_cnt = gcmd.get_int('C', 1)
        # for i in range(read_cnt):
        #     self.gcode.run_script_from_command('BED_MESH_CALIBRATE')
        #     self.gcode.run_script_from_command('BED_MESH_OUTPUT')

        # x_cnt = self.bed_mesh.bmc.mesh_config['x_count']
        # y_cnt = self.bed_mesh.bmc.mesh_config['y_count']
        # min_x, min_y = self.bed_mesh.bmc.mesh_min
        # max_x, max_y = self.bed_mesh.bmc.mesh_max

        # x_len = (max_x - min_x) / x_cnt
        # y_len = (max_y - min_y) / y_cnt

        # res1 = []
        # for i in range(x_cnt * y_cnt):
        #     res1.append([int((i % x_cnt) * x_len + min_x), int(int(i / y_cnt) * int(y_len) + min_y), 0.01 * i])
        self.ck_and_raise_error(True, PR_ERR_CODE_G28_Z_DETECTION_TIMEOUT)
        pass

def load_config(config):
    vrt = PRTouchEndstopWrapper(config)
    config.get_printer().add_object('probe', probe.PrinterProbe(config, vrt))
    return vrt


# /home/cc/moonraker-env/bin/python3.10 /home/cc/moonraker/moonraker/moonraker.py -d /home/cc/printer_data
# sudo service klipper stop
# /home/cc/klippy-env/bin/python3.10 /home/cc/klipper/klippy/klippy.py /home/cc/printer_data/config/printer.cfg -a /home/cc/printer_data/comms/klippy.sock -l /home/cc/printer_data/logs/klippy.log
# ./micropython /home/cc/klipper/klippy/klippy.py /home/cc/printer_data/config/printer.cfg -a /home/cc/printer_data/comms/klippy.sock -l /home/cc/printer_data/logs/klippy.log
# /home/cc/klippy-env/bin/python3.10 /home/cc/micropython_test/klipper/klippy/klippy.py /home/cc/printer_data/config/printer.cfg -a /home/cc/printer_data/comms/klippy.sock -l /home/cc/printer_data/logs/klippy.log
