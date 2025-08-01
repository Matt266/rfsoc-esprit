import pynq
from pynq import Overlay, MMIO, allocate
import rfsystem
import xrfclk
import xrfdc
import numpy as np
import time
import os
import subprocess

import importlib.util
import os
driver_path = os.path.join('hls-esprit', 'pynq_driver', 'esprit_driver.py')
spec = importlib.util.spec_from_file_location("esprit_driver", driver_path)
esprit_driver = importlib.util.module_from_spec(spec)
spec.loader.exec_module(esprit_driver)

MODULE_PATH = os.path.dirname(os.path.realpath(__file__))
CLOCKWIZARD_LOCK_ADDRESS = 0x0004
CLOCKWIZARD_RESET_ADDRESS = 0x0000
CLOCKWIZARD_RESET_TOKEN = 0x000A
MTS_START_TILE = 0b0001
RFSOC4X2_ADC_TILES = 0b0101
MAX_ADC_TILES = 4
ADC_REF_TILE = 2

# RFSoC 4x2 Reference Manual Clocking Scheme: LMK OUT0 245.76 MHZ --> LMX 491.52 MHZ 
RFSOC4X2_LMK_FREQ = 245.76
RFSOC4X2_LMX_FREQ = 491.52


class RFSoC4x2_ESPRIT(Overlay):
    """Overlay for DoA Estimation with ESPRIT on the RFSoC4x2"""
    def __init__(self, bitfile_name='rfsoc4x2-esprit.xsa', **kwargs):
        xrfclk.set_ref_clks(lmk_freq = RFSOC4X2_LMK_FREQ, lmx_freq = RFSOC4X2_LMX_FREQ)
        time.sleep(0.5)        
        super().__init__(resolve_binary_path(bitfile_name), **kwargs)
        self.xrfdc = self.RFDC.RFDC
        self.xrfdc.mts_adc_config.RefTile = ADC_REF_TILE  # ADC tile distributing reference clock

        # invert channel4 / ADCD on RFSoC4x2 for MTS
        # as ADCD is connected inversed on the RFSOC4x2 PCB 
        # see: https://discuss.pynq.io/t/no-mts-on-rfsoc4x2/5727/2
        esprit = self.esprit_0
        esprit.invert_in4_real = True
        esprit.invert_in4_imag = True

    def init_adcs(self, freq=2400.0):
        for i in [0,2]:
            adc_tile = self.xrfdc.adc_tiles[i]
            for j in [0,1]:
                adc_block = adc_tile.blocks[j]
                adc_block.MixerSettings = {
                    'CoarseMixFreq':  xrfdc.COARSE_MIX_BYPASS,
                    'EventSource':    xrfdc.EVNT_SRC_TILE,
                    'FineMixerScale': xrfdc.MIXER_SCALE_1P0,
                    'Freq':           freq,
                    'MixerMode':      xrfdc.MIXER_MODE_R2C,
                    'MixerType':      xrfdc.MIXER_TYPE_FINE,
                    'PhaseOffset':    0.0
                }
                adc_block.NyquistZone = 2

                adc_block.UpdateEvent(xrfdc.EVENT_MIXER)
                adc_tile.SetupFIFO(True)
                time.sleep(1.0)

                # Optional but required to keep the Gain calibration frozen during periods with low signal strength.
                adc_block.CalFreeze["FreezeCalibration"] = 1;

    def __reset_mts_alignment_engine(self):
        """ Resets the MTS alignment engine"""
        self.xrfdc.mts_adc_config.Tiles = MTS_START_TILE # turn only one tile on first
        self.xrfdc.mts_adc_config.SysRef_Enable = 1
        self.xrfdc.mts_adc_config.Target_Latency = -1
        self.xrfdc.mts_adc()
        # Reset MTS ClockWizard MMCM - refer to PG065
        self.CLK.MTSclkwiz.mmio.write_reg(CLOCKWIZARD_RESET_ADDRESS, CLOCKWIZARD_RESET_TOKEN)
        time.sleep(0.1)
        # Reset ADC FIFO of only RFSOC4X2 tiles - restarts MTS engine
        for toggleValue in range(0,1):
            bitvector = RFSOC4X2_ADC_TILES
            for n in range(MAX_ADC_TILES):
                if (bitvector & 0x1):
                    self.xrfdc.adc_tiles[n].SetupFIFOBoth(toggleValue)
                bitvector = bitvector >> 1

        self.verify_clock_tree()

    def __get_max_adc_latency(self):
        """Reports maximum measured latency for the ADCs"""
        self.__reset_mts_alignment_engine()

        # Run MTS Sync with TargetLatency -1 to "discover" ADC latencies
        self.xrfdc.mts_adc_config.Tiles = RFSOC4X2_ADC_TILES
        self.xrfdc.mts_adc_config.SysRef_Enable = 1
        self.xrfdc.mts_adc_config.Target_Latency = -1
        self.xrfdc.mts_adc()

        # Return highest latency 
        max_adc_latency = 0
        bitvector = RFSOC4X2_ADC_TILES
        for n in range(MAX_ADC_TILES):
            if (bitvector & 0x1):
                adc_latency = self.xrfdc.mts_adc_config.Latency[n]
                if(adc_latency > max_adc_latency):
                    max_adc_latency = adc_latency
            bitvector = bitvector >> 1

        return max_adc_latency

    def sync_tiles(self, adc_latency_margin=0.1):
        """ Configures RFSoC MTS alignment"""
        max_adc_latency = self.__get_max_adc_latency()
        target_latency = int(max_adc_latency + np.ceil(adc_latency_margin*max_adc_latency))

        # Set MTS to the target latency 
        self.__reset_mts_alignment_engine()
        self.xrfdc.mts_adc_config.Tiles = RFSOC4X2_ADC_TILES
        self.xrfdc.mts_adc_config.SysRef_Enable = 1
        self.xrfdc.mts_adc_config.Target_Latency = target_latency
        self.xrfdc.mts_adc()

        # Return the set latency if mts was enabled succesfully (otherwise mts_adc() should raise an exception).
        return target_latency

    def verify_clock_tree(self):
        """ Verify the PL and PL_SYSREF clocks are active by verifying an MMCM is in the LOCKED state"""
        Xstatus = self.CLK.MTSclkwiz.read(CLOCKWIZARD_LOCK_ADDRESS) # reads the LOCK register
        # the ClockWizard AXILite registers are NOT fully mapped: refer to PG065
        if (Xstatus != 1):
            raise Exception("The MTS ClockTree has failed to LOCK. Please verify board clocking configuration")
        
    def receive_data(self, size):  
        """
        Receive a number of packages (size) from the esprit.
        """
        esprit = self.esprit_0
        dma_esprit = self.DMA.axi_dma

        # allocate buffers and start DMA transfer
        # DMA will not actually transfer anything because the packet generator is not triggered
        # for RFSoC4x2: 4 Antennas -> 1 Number Sources + 3 DoAs -> 4*32bit packages
        buffer_esprit = allocate(shape=(4*size), dtype=np.int32)

        dma_esprit.recvchannel.transfer(buffer_esprit)

        # configure packet generation
        esprit.axis_packet_size = size
        esprit.auto_restart_counter = size
        esprit.ctrl_auto_restart = True

        # trigger packet generator by setting the global trigger bit
        esprit.ctrl_ap_start = True

        # wait for results to arrive
        dma_esprit.recvchannel.wait()

        # convert buffer format to python array
        data_esprit = np.array(buffer_esprit)

        # release dma transfer buffer
        buffer_esprit.freebuffer()

        # each package consists of 4 int32:
        # 1 Number Sources on index 0 (actual int32)
        # 3 DoAs on index 1-3 (float32 viewed as int32)
        #   1. reshape into groups of 4
        data_esprit = data_esprit.reshape(-1, 4)
        #   2. extract source numbers and doas
        num_sources_list = data_esprit[:, 0].tolist()
        doas_list = data_esprit[:, 1:4].view(np.float32).tolist()
        return num_sources_list, doas_list

def resolve_binary_path(bitfile_name):
    """ this helper function is necessary to locate the bit file during overlay loading"""
    if os.path.isfile(bitfile_name):
        return bitfile_name
    elif os.path.isfile(os.path.join(MODULE_PATH, bitfile_name)):
        return os.path.join(MODULE_PATH, bitfile_name)
    else:
        raise FileNotFoundError(f'Cannot find {bitfile_name}.')