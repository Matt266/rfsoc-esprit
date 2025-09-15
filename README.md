# RFSoC4x2 PYNQ Overlay for Usage of the HLS-ESPRIT
All necessary files for creating the Vivado project are included.
- [`hls-esprit/`](https://github.com/Matt266/hls-esprit.git) is the Vitis HLS project containing the ESPRIT implementation and its PYNQ driver.
- `rfsoc4x2-esprit.ipynb` is a Jupyter Notebook containing the code for the test measurements, showing example usage of the ESPRIT IP.
- `rfsoc4x2-esprit.py` defines the PYNQ overlay, handling some details like ADC synchronization via MTS
