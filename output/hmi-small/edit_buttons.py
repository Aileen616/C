from gui import *


def prop(y, value):
    tap(1820, y)
    key('^a' + str(value) + '{ENTER}')


focus()
for index, x in enumerate((8, 84, 160)):
    if index:
        tap(40, 327)
    prop(771, 72)
    prop(793, 42)
    prop(724, x)
    prop(747, 270)
    tap(983, 874)
    snap('button' + str(index + 1))
key('^s')
tap(181, 60)
time.sleep(1)
snap('compiled')
