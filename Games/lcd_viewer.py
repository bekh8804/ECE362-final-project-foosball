"""Display the RP2350 LCD in a PC window. Requires pillow and pyserial."""
import argparse
from functools import lru_cache
from PIL import Image, ImageDraw, ImageFont

WIDTH, HEIGHT = 320, 240
PREFIX = b'@LCD '


def rgb565(value):
    n = int(value, 16)
    if not 0 <= n <= 65535:
        raise ValueError('invalid RGB565')
    return (((n >> 11) & 31) * 255 // 31,
            ((n >> 5) & 63) * 255 // 63, (n & 31) * 255 // 31)


@lru_cache(maxsize=512)
def glyph(character, scale):
    # Approximate a 6x8 transparent bitmap font; not the team's actual LCD font.
    font = ImageFont.load_default()
    left, top, right, bottom = font.getbbox(character)
    _, ref_top, _, ref_bottom = font.getbbox('Ag')
    top, bottom = min(top, ref_top), max(bottom, ref_bottom)
    width = max(1, right - min(0, left))
    im = Image.new('L', (width, max(1, bottom - top)))
    ImageDraw.Draw(im).text((-min(0, left), -top), character, font=font, fill=255)
    return im.resize((6 * scale, 8 * scale), Image.Resampling.NEAREST).point(lambda p: 255 if p >= 128 else 0)


class LCD:
    def __init__(self):
        self.image = Image.new('RGB', (WIDTH, HEIGHT))
        self.buffer = bytearray()
        self.bad_lines = 0
        self.frames = 0

    def command(self, raw):
        if not raw.startswith(PREFIX):
            return None
        args = raw[len(PREFIX):].decode('ascii').split()
        op, a = args[0], args[1:]
        d = ImageDraw.Draw(self.image)
        if op == 'C' and len(a) == 1:
            self.image.paste(rgb565(a[0]), (0, 0, WIDTH, HEIGHT))
        elif op == 'P' and len(a) == 3:
            x, y = map(int, a[:2])
            if 0 <= x < WIDTH and 0 <= y < HEIGHT:
                d.point((x, y), fill=rgb565(a[2]))
        elif op == 'R' and len(a) == 5:
            x, y, w, h = map(int, a[:4])
            if w > 0 and h > 0:
                d.rectangle((x, y, x+w-1, y+h-1), fill=rgb565(a[4]))
        elif op == 'L' and len(a) == 5:
            d.line(tuple(map(int, a[:4])), fill=rgb565(a[4]))
        elif op == 'T' and len(a) == 5:
            x, y = map(int, a[:2]); color = rgb565(a[2]); scale = int(a[3])
            if not 1 <= scale <= 32:
                raise ValueError('invalid text scale')
            for ch in bytes.fromhex(a[4]).decode('latin-1'):
                mask = glyph(ch, scale)
                self.image.paste(color, (x, y, x+mask.width, y+mask.height), mask)
                x += 6 * scale
        elif op == 'F' and not a:
            self.frames += 1
            return self.image.copy()
        else:
            raise ValueError('invalid LCD command')
        return None

    def feed(self, data, debug=False):
        self.buffer.extend(data)
        lines = self.buffer.split(b'\n')
        self.buffer = bytearray(lines.pop())
        if len(self.buffer) > 8192:
            self.buffer.clear()
        frame = None
        for line in lines:
            line = line.rstrip(b'\r')
            if not line.startswith(PREFIX):
                if debug and line:
                    print(line.decode('utf-8', errors='replace'), flush=True)
                continue
            try:
                completed = self.command(line)
                if completed is not None:
                    frame = completed
            except (ValueError, IndexError, UnicodeError, OverflowError):
                self.bad_lines += 1
        return frame


def main():
    import time
    import tkinter as tk
    from PIL import ImageTk
    import serial
    from serial.tools import list_ports

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', nargs='?', help='Serial port, e.g. COM5 or /dev/ttyACM0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--scale', type=int, choices=range(1, 5), default=2)
    parser.add_argument('--debug', action='store_true', help='Print ordinary PCB log messages')
    parser.add_argument('--list', action='store_true', help='List serial ports and exit')
    a = parser.parse_args()
    if a.list or not a.port:
        ports = list(list_ports.comports())
        for p in ports:
            print(f'{p.device}: {p.description}')
        if not ports:
            print('No serial ports found.')
        if not a.list:
            print('Run: python lcd_viewer.py COM5   (replace COM5 with your port)')
        return

    root = tk.Tk()
    root.title(f'RP2350 LCD — {a.port}')
    root.resizable(False, False)
    lcd = LCD()
    screen = tk.Label(root, borderwidth=0, highlightthickness=0, bg='black')
    screen.pack()
    status = tk.StringVar(value=f'Connecting to {a.port}…')
    tk.Label(root, textvariable=status, anchor='w').pack(fill='x')
    conn = None
    last_attempt = last_request = 0.0
    start_frames = 0

    def show(frame):
        image = frame.resize((WIDTH*a.scale, HEIGHT*a.scale), Image.Resampling.NEAREST)
        screen.photo = ImageTk.PhotoImage(image)
        screen.configure(image=screen.photo)

    def request():
        nonlocal last_request
        if conn is not None:
            conn.write(b'R')
            last_request = time.monotonic()

    def poll():
        nonlocal conn, last_attempt, start_frames
        now = time.monotonic()
        try:
            if conn is None and now - last_attempt >= 1.0:
                last_attempt = now
                conn = serial.Serial(a.port, a.baud, timeout=0, write_timeout=0.1)
                lcd.buffer.clear()
                start_frames = lcd.frames
                request()
                status.set(f'{a.port}: waiting for LCD frame…')
            if conn is not None:
                if lcd.frames == start_frames and now - last_request >= 1.0:
                    request()
                waiting = conn.in_waiting
                if waiting:
                    frame = lcd.feed(conn.read(min(waiting, 65536)), a.debug)
                    if frame is not None:
                        show(frame)
                        status.set(f'{a.port} | Frame {lcd.frames} | Invalid commands: {lcd.bad_lines}')
        except (serial.SerialException, OSError) as e:
            if conn is not None:
                try: conn.close()
                except OSError: pass
            conn = None
            last_attempt = now
            status.set(f'{a.port}: disconnected / busy; retrying…')
            if a.debug: print(e, flush=True)
        root.after(8, poll)

    def close():
        if conn is not None:
            conn.close()
        root.destroy()

    def manual_refresh(_event=None):
        try: request()
        except (serial.SerialException, OSError): pass

    root.bind('<r>', manual_refresh)
    root.protocol('WM_DELETE_WINDOW', close)
    show(lcd.image)
    root.after(0, poll)
    root.mainloop()


if __name__ == '__main__':
    main()
