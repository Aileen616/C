from gui import *

commands = (base / 'fixture_small.bin').read_bytes().split(b'\xff\xff\xff')
tap(560, 756)
key('^a')
paste('\r\n'.join(c.decode('ascii') for c in commands if c))
tap(821, 823)
time.sleep(.6)
snap('sim_extrema')
tap(882, 578)
tap(959, 578)
tap(1035, 578)
snap('sim_buttons')
