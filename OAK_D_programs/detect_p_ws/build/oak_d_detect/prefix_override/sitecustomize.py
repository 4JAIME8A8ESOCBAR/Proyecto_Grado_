import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/andres/Documents/Proyecto_G/OAK_D_programs/detect_p_ws/install/oak_d_detect'
