import pynq
from pynq import Overlay, MMIO, allocate
import rfsystem
import xrfclk
import xrfdc
import numpy as np
import time
import os
import subprocess
from tlast_generator import tlast_generator_driver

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


class CaptureADCsMTS(Overlay):
    """Overlay to capture coherent IQ Data from all ADCs"""
    def __init__(self, bitfile_name='CaptureADCsMTS.xsa', **kwargs):
        xrfclk.set_ref_clks(lmk_freq = RFSOC4X2_LMK_FREQ, lmx_freq = RFSOC4X2_LMX_FREQ)
        time.sleep(0.5)        
        super().__init__(resolve_binary_path(bitfile_name), **kwargs)
        self.xrfdc = self.RFDC.RFDC
        self.xrfdc.mts_adc_config.RefTile = ADC_REF_TILE  # ADC tile distributing reference clock

        # invert channel4 / ADCD on RFSoC4x2 for MTS
        # as ADCD is connected inversed on the RFSOC4x2 PCB 
        # see: https://discuss.pynq.io/t/no-mts-on-rfsoc4x2/5727/2
        tlast_generator = self.DMA.tlast_generator
        tlast_generator.invert_in4_real = True
        tlast_generator.invert_in4_imag = True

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
        Receive a number of samples (size) from the adcs to a complex double array.
        """
        tlast_generator = self.DMA.tlast_generator
        dma_adca_real = self.DMA.adca_dma_real
        dma_adcb_real = self.DMA.adcb_dma_real
        dma_adcc_real = self.DMA.adcc_dma_real
        dma_adcd_real = self.DMA.adcd_dma_real
        dma_adca_imag = self.DMA.adca_dma_imag
        dma_adcb_imag = self.DMA.adcb_dma_imag
        dma_adcc_imag = self.DMA.adcc_dma_imag
        dma_adcd_imag = self.DMA.adcd_dma_imag

        # allocate buffers and start DMA transfer
        # DMA will not actually transfer anything because the packet generator is not triggered
        buffer_adca_real = allocate(shape=(size), dtype=np.int16)
        buffer_adcb_real = allocate(shape=(size), dtype=np.int16)
        buffer_adcc_real = allocate(shape=(size), dtype=np.int16)
        buffer_adcd_real = allocate(shape=(size), dtype=np.int16)
        buffer_adca_imag = allocate(shape=(size), dtype=np.int16)
        buffer_adcb_imag = allocate(shape=(size), dtype=np.int16)
        buffer_adcc_imag = allocate(shape=(size), dtype=np.int16)
        buffer_adcd_imag = allocate(shape=(size), dtype=np.int16)

        dma_adca_real.recvchannel.transfer(buffer_adca_real)
        dma_adcb_real.recvchannel.transfer(buffer_adcb_real)
        dma_adcc_real.recvchannel.transfer(buffer_adcc_real)
        dma_adcd_real.recvchannel.transfer(buffer_adcd_real)
        dma_adca_imag.recvchannel.transfer(buffer_adca_imag)
        dma_adcb_imag.recvchannel.transfer(buffer_adcb_imag)
        dma_adcc_imag.recvchannel.transfer(buffer_adcc_imag)
        dma_adcd_imag.recvchannel.transfer(buffer_adcd_imag)

        # configure packet generation
        tlast_generator.packet_size = size
        tlast_generator.auto_restart_counter = size
        tlast_generator.ctrl_auto_restart = True

        # trigger packet generator by setting the global trigger bit
        tlast_generator.ctrl_ap_start = True

        # wait for results to arrive
        dma_adca_real.recvchannel.wait()
        dma_adcb_real.recvchannel.wait()
        dma_adcc_real.recvchannel.wait()
        dma_adcd_real.recvchannel.wait()
        dma_adca_imag.recvchannel.wait()
        dma_adcb_imag.recvchannel.wait()
        dma_adcc_imag.recvchannel.wait()
        dma_adcd_imag.recvchannel.wait()

        # convert buffer format to python array
        data_adca_real = np.array(buffer_adca_real)
        data_adcb_real = np.array(buffer_adcb_real)
        data_adcc_real = np.array(buffer_adcc_real)
        data_adcd_real = np.array(buffer_adcd_real)
        data_adca_imag = np.array(buffer_adca_imag)
        data_adcb_imag = np.array(buffer_adcb_imag)
        data_adcc_imag = np.array(buffer_adcc_imag)
        data_adcd_imag = np.array(buffer_adcd_imag)

        # release dma transfer buffer
        buffer_adca_real.freebuffer()
        buffer_adcb_real.freebuffer()
        buffer_adcc_real.freebuffer()
        buffer_adcd_real.freebuffer()
        buffer_adca_imag.freebuffer()
        buffer_adcb_imag.freebuffer()
        buffer_adcc_imag.freebuffer()
        buffer_adcd_imag.freebuffer()

        # convert to double data type, normalize it, and return result
        data_adca_real = np.divide(data_adca_real.astype('double'), 2**15-1)
        data_adcb_real = np.divide(data_adcb_real.astype('double'), 2**15-1)
        data_adcc_real = np.divide(data_adcc_real.astype('double'), 2**15-1)
        data_adcd_real = np.divide(data_adcd_real.astype('double'), 2**15-1)
        data_adca_imag = np.divide(data_adca_imag.astype('double'), 2**15-1)
        data_adcb_imag = np.divide(data_adcb_imag.astype('double'), 2**15-1)
        data_adcc_imag = np.divide(data_adcc_imag.astype('double'), 2**15-1)
        data_adcd_imag = np.divide(data_adcd_imag.astype('double'), 2**15-1)

        data_adca = data_adca_real + 1j* data_adca_imag
        data_adcb = data_adcb_real + 1j* data_adcb_imag
        data_adcc = data_adcc_real + 1j* data_adcc_imag
        data_adcd = data_adcd_real + 1j* data_adcd_imag
        return data_adca[0:size], data_adcb[0:size], data_adcc[0:size], data_adcd[0:size]

def resolve_binary_path(bitfile_name):
    """ this helper function is necessary to locate the bit file during overlay loading"""
    if os.path.isfile(bitfile_name):
        return bitfile_name
    elif os.path.isfile(os.path.join(MODULE_PATH, bitfile_name)):
        return os.path.join(MODULE_PATH, bitfile_name)
    else:
        raise FileNotFoundError(f'Cannot find {bitfile_name}.')