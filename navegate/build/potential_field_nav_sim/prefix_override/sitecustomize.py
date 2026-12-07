import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/andres/Documents/Proyecto_G/navegate/install/potential_field_nav_sim'
