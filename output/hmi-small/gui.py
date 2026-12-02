import sys,time
from PIL import ImageGrab
from pywinauto import keyboard, mouse
from pywinauto.clipboard import GetData
import win32gui,win32clipboard,win32con
from pathlib import Path
base=Path(__file__).parent
def tap(x,y):
 mouse.press(coords=(x,y));time.sleep(.1);mouse.release(coords=(x,y));time.sleep(.25)
def dbl(x,y):
 mouse.double_click(coords=(x,y));time.sleep(.3)
def key(keys):
 keyboard.send_keys(keys,pause=.03);time.sleep(.18)
def paste(value):
 win32clipboard.OpenClipboard()
 try:
  win32clipboard.EmptyClipboard()
  win32clipboard.SetClipboardText(value,win32con.CF_UNICODETEXT)
 finally:win32clipboard.CloseClipboard()
 key('^v')
def snap(name='view',box=None):
 time.sleep(.25)
 ImageGrab.grab(bbox=box).save(base/(name+'.png'))
import win32api
def focus():
 h=72840
 if win32gui.GetWindowRect(h)[0]>100:
  win32gui.ShowWindow(h,win32con.SW_RESTORE)
  win32gui.SetWindowPos(h,win32con.HWND_TOP,10,10,1500,900,0)
  win32gui.ShowWindow(h,win32con.SW_MAXIMIZE)
 if win32gui.GetForegroundWindow()!=h:
  win32api.keybd_event(win32con.VK_MENU,0,0,0)
  win32api.keybd_event(win32con.VK_MENU,0,win32con.KEYEVENTF_KEYUP,0)
  win32gui.SetForegroundWindow(h)
  time.sleep(.2)
 assert win32gui.GetForegroundWindow()==h
def open_dialog_file(path):
 from pywinauto import Desktop
 h=win32gui.GetForegroundWindow()
 root=Desktop(backend='win32').window(handle=h)
 assert win32gui.GetClassName(h)=='#32770', (h,win32gui.GetClassName(h))
 edits=[c for c in root.descendants() if c.class_name()=='Edit' and c.is_visible()]
 assert edits
 edit=edits[0]
 edit.set_edit_text(str(path))
 accept=win32gui.GetDlgItem(h,1)
 assert accept
 r=win32gui.GetWindowRect(accept)
 tap((r[0]+r[2])//2,(r[1]+r[3])//2)
if len(sys.argv)>1:exec(sys.argv[1])
