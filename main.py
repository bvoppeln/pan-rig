"""
main.py -- Pan-Rig / Video Gimbal
=================================

Raspberry Pi Pico W, MicroPython.

  TMC2209 (MKS V2.0), STEP/DIR plus UART fuer die Stromeinstellung
  NEMA 17 Pancake 17HE08-1004S
  AB Shutter 3 (BLE-Auslöser fuers Smartphone) ueber 2N7000

Steuerung: BLE NUS  <--  Web-App auf GitHub Pages.

Alles laeuft in einer kooperativen Hauptschleife auf ticks_us-Basis.
Im Betrieb gibt es kein time.sleep -- deshalb bleiben Schrittausgabe,
BLE und der Shutter-Keepalive gleichzeitig lebendig.

Kopieren:  mpremote fs cp main.py :main.py   und  mpremote reset
"""

import bluetooth
from machine import Pin, UART
from micropython import const
from time import ticks_us, ticks_ms, ticks_add, ticks_diff, sleep_us

# --------------------------------------------------------------------------
# Pins  (wie in der bisherigen Verdrahtung)
# --------------------------------------------------------------------------
PIN_STEP = 2
PIN_DIR  = 3
PIN_EN   = 4          # active low
PIN_MS1  = 5
PIN_MS2  = 6          # MS1=0, MS2=0  ->  1/8 Microstepping
PIN_UART_TX = 0       # GP0, Pin 1 --> 470 Ohm --> UART-Pin des TMC2209
PIN_UART_RX = 1       # GP1, Pin 2, nur fuer die Diagnose noetig
PIN_TRIG = 15         # Gate 2N7000 --> Taster S2 des AB Shutter 3
                      # >>> falls du einen anderen GPIO benutzt: hier aendern

# --------------------------------------------------------------------------
# Konfiguration
# --------------------------------------------------------------------------
SPR            = const(1600)   # Steps pro 360 Grad bei 1/8 Microstepping
STEP_PULSE_US  = const(3)      # Laenge des STEP-Impulses
RAMP_STEPS     = const(300)    # sanftes An- und Auslaufen des Schwenks

SHUTTER_MS     = const(150)    # Haltezeit fuer echtes Ausloesen
KEEPALIVE_MS   = const(10000)  # Keepalive-Intervall im Leerlauf
LEAD_MS        = const(1500)   # Vorlauf nach Aufnahmestart, vor dem Schwenk
TRAIL_MS       = const(1500)   # Nachlauf nach dem Schwenk, vor Aufnahmestopp
STATUS_MIN_MS  = const(150)    # schnellste Folge von Statusmeldungen
STATUS_MAX_MS  = const(700)    # Lebenszeichen, auch wenn sich nichts aendert
IDLE_OFF_MS    = const(3000)   # Treiber nach dieser Ruhezeit stromlos schalten
HOLD_WHEN_IDLE = True          # Motor haelt dauerhaft Strom. Haelt die Powerbank
                               # wach, kostet etwas Waerme. False nur bei Netzteil.

# Powerbank wachhalten, ohne Zusatzbauteil: der Motor zittert in grossen
# Abstaenden kurz, zieht dabei vollen Laufstrom und setzt den Abschalttimer
# der Bank zurueck. Das Zittern bleibt unter einem Grad und hebt sich auf.
PB_WAKE           = True
PB_INTERVAL_MS    = const(15000)  # Abstand zwischen zwei Weckimpulsen
PB_BURST_MS       = const(1500)    # Dauer eines Weckimpulses
PB_AMPLITUDE      = const(3)      # Mikroschritte je Richtung, 3 = 0,68 Grad
PB_STEP_US        = const(700)    # Schritttakt waehrend des Impulses
PB_WHEN_RECORDING = False         # True = auch bei laufender Aufnahme

DEVICE_NAME    = "PanRig"
FW             = "1.6"

# TMC2209 per UART: Stillstandsabsenkung abschalten, damit der Motor auch
# im Stand den vollen Strom zieht und die Powerbank wach bleibt.
TMC_UART       = True          # False = reiner STEP/DIR-Betrieb wie bisher
TMC_ADDR       = 0             # MS1 = MS2 = Masse  ->  Adresse 0
TMC_BAUD       = 115200
TMC_IHOLD      = 31            # Haltestrom, 31 = voller Laufstrom
TMC_IRUN       = 31            # Laufstrom, 31 = volle Vref-Einstellung
TMC_REFRESH_MS = const(10000)  # Register regelmaessig neu schreiben

# --------------------------------------------------------------------------
# Hardware
# --------------------------------------------------------------------------
STEP = Pin(PIN_STEP, Pin.OUT, value=0)
DIR  = Pin(PIN_DIR,  Pin.OUT, value=1)
EN   = Pin(PIN_EN,   Pin.OUT, value=1)     # 1 = Treiber aus
MS1  = Pin(PIN_MS1,  Pin.OUT, value=0)
MS2  = Pin(PIN_MS2,  Pin.OUT, value=0)
TRIG = Pin(PIN_TRIG, Pin.OUT, value=0)

# --------------------------------------------------------------------------
# TMC2209 UART, nur Schreiben
# --------------------------------------------------------------------------
_REG_GCONF      = const(0x00)
_REG_IHOLD_IRUN = const(0x10)

# GCONF:
#   bit 0  I_scale_analog = 1   Strom weiter ueber das Poti (Vref)
#   bit 6  pdn_disable    = 1   PDN_UART steuert keine Absenkung mehr
#   bit 7  mstep_reg_sel  = 0   Microstepping weiter ueber MS1/MS2
#   bit 8  multistep_filt = 1   Werkseinstellung
_GCONF_VALUE = 0x141

tmc_uart = None
if TMC_UART:
    tmc_uart = UART(0, baudrate=TMC_BAUD,
                    tx=Pin(PIN_UART_TX), rx=Pin(PIN_UART_RX))


def _crc8(data):
    """CRC-Verfahren aus dem TMC2209-Datenblatt."""
    crc = 0
    for byte in data:
        for _ in range(8):
            if ((crc >> 7) ^ (byte & 0x01)) & 0x01:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
            byte >>= 1
    return crc


def tmc_write(reg, value):
    if tmc_uart is None:
        return
    d = bytearray((0x05, TMC_ADDR, reg | 0x80,
                   (value >> 24) & 0xFF, (value >> 16) & 0xFF,
                   (value >> 8) & 0xFF, value & 0xFF))
    d.append(_crc8(d))
    tmc_uart.write(d)


def tmc_read(reg):
    """Register lesen. Setzt voraus, dass Pin 2 direkt am UART-Stift haengt.
    Die eigenen gesendeten Bytes kommen dabei mit zurueck, deshalb wird die
    Antwort im Empfangspuffer gesucht statt blind gelesen."""
    if tmc_uart is None:
        return None
    while tmc_uart.any():
        tmc_uart.read()
    d = bytearray((0x05, TMC_ADDR, reg & 0x7F))
    d.append(_crc8(d))
    tmc_uart.write(d)

    buf = bytearray()
    t0 = ticks_ms()
    while ticks_diff(ticks_ms(), t0) < 60:
        if tmc_uart.any():
            chunk = tmc_uart.read()
            if chunk:
                buf += chunk
            if len(buf) >= 12:
                break

    for i in range(len(buf) - 7):
        if buf[i] == 0x05 and buf[i + 1] == 0xFF and buf[i + 2] == (reg & 0x7F):
            f = buf[i:i + 8]
            if _crc8(f[:7]) == f[7]:
                return (f[3] << 24) | (f[4] << 16) | (f[5] << 8) | f[6]
    return None


def tmc_diag():
    """Sagt, ob der Treiber die Befehle annimmt. Ohne den Draht an Pin 2
    bleibt die Antwort aus -- das ist dann kein Fehler, nur fehlende
    Rueckmeldung. Den Erfolg erkennst du dann am Stromverbrauch."""
    before = tmc_read(0x02)
    tmc_write(_REG_GCONF, _GCONF_VALUE)
    after = tmc_read(0x02)
    gconf = tmc_read(0x00)

    if before is None and after is None:
        print("TMC: keine Antwort. Pin 2 nicht verdrahtet, oder der UART-Stift")
        print("     ist auf dem Modul nicht mit dem Chip verbunden.")
        return "D:stumm"

    if before is not None and after is not None and after != before:
        print("TMC: Schreibvorgang angekommen, IFCNT", before, "->", after)
    else:
        print("TMC: antwortet, zaehlt aber nicht hoch. Pruefe MS1 und MS2.")

    if gconf is not None:
        print("TMC: GCONF =", hex(gconf),
              "-> Absenkung", "AUS" if gconf & 0x40 else "AN")
        return "D:gconf%03x" % (gconf & 0xFFF)
    return "D:teilweise"


def tmc_setup():
    """Schreibvorgaenge sind idempotent, deshalb darf das beliebig oft laufen.
    Faellt die Motorspannung kurz weg, setzt der Treiber seine Register
    zurueck -- der regelmaessige Refresh stellt sie wieder her."""
    if tmc_uart is None:
        return
    ihold_irun = (1 << 16) | ((TMC_IRUN & 0x1F) << 8) | (TMC_IHOLD & 0x1F)
    tmc_write(_REG_GCONF, _GCONF_VALUE)
    tmc_write(_REG_IHOLD_IRUN, ihold_irun)

# --------------------------------------------------------------------------
# BLE  (Nordic UART Service -- dasselbe Profil wie im LED-Versuch)
# --------------------------------------------------------------------------
_IRQ_CENTRAL_CONNECT    = const(1)
_IRQ_CENTRAL_DISCONNECT = const(2)
_IRQ_GATTS_WRITE        = const(3)

_FLAG_READ   = const(0x0002)
_FLAG_WRITE  = const(0x0008)
_FLAG_NOTIFY = const(0x0010)
_FLAG_WRITE_NR = const(0x0004)

_UART_UUID = bluetooth.UUID("6E400001-B5FB-4995-9FCF-C8A3A421CFC2")
_TX_UUID   = bluetooth.UUID("6E400003-B5FB-4995-9FCF-C8A3A421CFC2")
_RX_UUID   = bluetooth.UUID("6E400002-B5FB-4995-9FCF-C8A3A421CFC2")

_UART_SERVICE = (
    _UART_UUID,
    (
        (_TX_UUID, _FLAG_READ | _FLAG_NOTIFY),
        (_RX_UUID, _FLAG_WRITE | _FLAG_WRITE_NR),
    ),
)


def _adv_payload(name):
    p = bytearray()
    p += bytes((2, 0x01, 0x06))            # Flags: General Discoverable
    n = name.encode()
    p += bytes((len(n) + 1, 0x09)) + n     # Complete Local Name
    return p


class Link:
    """Duennste moegliche NUS-Huelle. Empfangenes landet in der Queue und
    wird in der Hauptschleife abgearbeitet -- nie im IRQ."""

    def __init__(self, name=DEVICE_NAME):
        self._ble = bluetooth.BLE()
        self._ble.active(True)
        self._ble.irq(self._irq)
        ((self._tx, self._rx),) = self._ble.gatts_register_services((_UART_SERVICE,))
        self._ble.gatts_set_buffer(self._rx, 64, True)
        self._conn = None
        self._payload = _adv_payload(name)
        self.queue = []
        self.advertise()

    def advertise(self):
        self._ble.gap_advertise(100_000, adv_data=self._payload)

    def _irq(self, event, data):
        if event == _IRQ_CENTRAL_CONNECT:
            conn, _, _ = data
            self._conn = conn
        elif event == _IRQ_CENTRAL_DISCONNECT:
            self._conn = None
            self.queue.append("S")          # Verbindung weg -> anhalten
            self.advertise()
        elif event == _IRQ_GATTS_WRITE:
            conn, handle = data
            if handle == self._rx:
                raw = self._ble.gatts_read(self._rx)
                if len(self.queue) < 8:
                    self.queue.append(raw)

    @property
    def connected(self):
        return self._conn is not None

    def send(self, text):
        if self._conn is None:
            return
        try:
            self._ble.gatts_notify(self._conn, self._tx, text)
        except OSError:
            pass


# --------------------------------------------------------------------------
# Zustand
# --------------------------------------------------------------------------
IDLE  = const(0)
LEAD  = const(1)
PAN   = const(2)
TRAIL = const(3)

_STATE_CHAR = ("I", "L", "P", "T")

state        = IDLE
recording    = False
direction    = 1
pos_steps    = 0

steps_target = 0
steps_done   = 0

delay_cur    = 60000.0   # us zwischen zwei Steps, mit Rampe
next_step    = 0

phase_until  = 0         # ms, fuer LEAD / TRAIL
auto_delay   = 20000     # us, Reisegeschwindigkeit des laufenden Schwenks
auto_record  = True

trig_off_at  = None      # ms, Ende des aktuellen Shutter-Impulses
next_keep    = 0         # ms, naechster Keepalive
keep_count   = 0         # gesendete Wach-Impulse, fuer die Diagnose
idle_since   = 0         # ms, seit wann steht der Motor
next_status  = 0         # ms, spaetestens dann wieder melden
status_floor = 0         # ms, fruehestens dann wieder melden
last_status  = ""

link = Link()


# --------------------------------------------------------------------------
# Bewegung
# --------------------------------------------------------------------------
def sec_to_delay(sec_per_360):
    """Sekunden fuer eine volle Umdrehung -> Pause zwischen zwei Steps."""
    d = sec_per_360 * 1000000.0 / SPR - STEP_PULSE_US
    if d < 400:
        d = 400
    elif d > 250000:
        d = 250000
    return int(d)


def driver_on():
    EN.value(0)


def driver_off():
    if not HOLD_WHEN_IDLE:
        EN.value(1)


def set_dir(d):
    global direction
    direction = 1 if d >= 0 else -1
    DIR.value(1 if direction > 0 else 0)


def ramped_delay():
    """Sanftes An- und Auslaufen: am Rand des Schwenks bis zu 4x langsamer."""
    r = RAMP_STEPS
    if steps_target < 2 * r:
        r = steps_target // 2 or 1
    edge = steps_done if steps_done < (steps_target - steps_done) else (steps_target - steps_done)
    x = edge / r
    if x > 1.0:
        x = 1.0
    f = 1.0 - x
    return auto_delay * (1.0 + 3.0 * f * f)


def start_auto(deg, sec360, d, rec):
    global state, steps_target, steps_done, auto_delay, auto_record
    global delay_cur, next_step, phase_until
    if state != IDLE:
        stop_motion()
    steps_target = int(round(SPR * abs(deg) / 360.0))
    if steps_target < 1:
        return
    steps_done = 0
    auto_delay = sec_to_delay(sec360)
    auto_record = bool(rec)
    set_dir(d)
    driver_on()
    delay_cur = float(auto_delay)
    if auto_record and not recording:
        shutter_press()
        state = LEAD
        phase_until = ticks_add(ticks_ms(), LEAD_MS)
    else:
        state = PAN
        next_step = ticks_us()


def stop_motion():
    """Bewegung beenden, Aufnahme laeuft ggf. weiter."""
    global state, idle_since
    state = IDLE
    idle_since = ticks_ms()
    driver_off()


def stop_all():
    """Not-Aus vom Bedienfeld: Bewegung stoppen, Automatik abbrechen."""
    stop_motion()


# --------------------------------------------------------------------------
# Shutter
# --------------------------------------------------------------------------
def shutter_press():
    """Echter Tastendruck: startet oder stoppt die Aufnahme."""
    global trig_off_at, recording
    if trig_off_at is not None:
        return
    TRIG.value(1)
    trig_off_at = ticks_add(ticks_ms(), SHUTTER_MS)
    recording = not recording


def shutter_keepalive():
    """Impuls von wenigen Mikrosekunden. Zu kurz, damit der BLE-Chip des
    Auslösers ihn als Tastendruck wertet -- aber lang genug, dass das
    Smartphone Tastaturaktivitaet sieht und die Kamera-App wach bleibt."""
    global keep_count
    if trig_off_at is not None:
        return
    TRIG.value(1)
    TRIG.value(0)
    keep_count += 1


def toggle_record():
    shutter_press()


# --------------------------------------------------------------------------
# Statusmeldung  (kurz halten: BLE-Nutzlast sind nur 20 Byte)
# --------------------------------------------------------------------------
def status_text():
    # Vorzeichenbehaftet und aufsummiert: 0 Grad ist die Stellung beim
    # Einschalten, +540 sind anderthalb Umdrehungen im Uhrzeigersinn.
    deg = int(pos_steps * 360 / SPR)
    return "S:%s%d,%d,%d" % (_STATE_CHAR[state], 1 if recording else 0,
                             deg, keep_count % 1000)


def push_status(force=False):
    """Beim Schwenken aendert sich die Gradzahl staendig -- deshalb hoechstens
    alle STATUS_MIN_MS senden, sonst verstopft die Meldung die BLE-Strecke."""
    global last_status, next_status, status_floor
    now = ticks_ms()
    t = status_text()
    if not force:
        if ticks_diff(now, status_floor) < 0:
            return
        if t == last_status and ticks_diff(now, next_status) < 0:
            return
    link.send(t)
    last_status  = t
    status_floor = ticks_add(now, STATUS_MIN_MS)
    next_status  = ticks_add(now, STATUS_MAX_MS)


# --------------------------------------------------------------------------
# Befehle
# --------------------------------------------------------------------------
def handle(raw):
    """
    A<grad>,<sek360>,<richtung>[,<rec>]   Automatikschwenk, z.B. A180,15,1,1
    S                                     Stopp
    R                                     Aufnahme starten / stoppen
    Z                                     Aufnahmeanzeige zuruecksetzen
    D                                     Treiber ausfragen, Ergebnis im REPL
    K                                     einzelner Wach-Impuls, loest nicht aus
    V                                     Firmware-Version melden
    ?                                     Status anfordern
    """
    global recording
    try:
        cmd = raw.decode().strip() if isinstance(raw, (bytes, bytearray)) else raw.strip()
    except Exception:
        return
    if not cmd:
        return
    k = cmd[0].upper()
    arg = cmd[1:]
    try:
        if k == "A":
            p = arg.split(",")
            deg = float(p[0])
            sec = float(p[1])
            d   = int(p[2]) if len(p) > 2 else 1
            rec = int(p[3]) if len(p) > 3 else 1
            start_auto(deg, sec, d, rec)
        elif k == "S":
            stop_all()
        elif k == "R":
            toggle_record()
        elif k == "Z":
            recording = False
        elif k == "D":
            link.send(tmc_diag())
        elif k == "K":
            shutter_keepalive()
        elif k == "V":
            link.send("V:" + FW)
        elif k == "?":
            pass
    except (ValueError, IndexError):
        link.send("E:cmd")
    push_status(True)


# --------------------------------------------------------------------------
# Hauptschleife
# --------------------------------------------------------------------------
def run():
    global state, delay_cur, next_step, steps_done, pos_steps
    global trig_off_at, next_keep, idle_since, phase_until

    # Mit HOLD_WHEN_IDLE den Treiber sofort bestromen, nicht erst bei der
    # ersten Bewegung -- sonst sieht die Powerbank nach dem Einschalten
    # keine Last und schaltet ab.
    if HOLD_WHEN_IDLE:
        EN.value(0)

    tmc_setup()
    next_tmc = ticks_add(ticks_ms(), TMC_REFRESH_MS)

    print("Pan-Rig", FW, "bereit, advertising als", DEVICE_NAME)
    if TMC_UART:
        print("TMC2209 per UART konfiguriert, Haltestrom", TMC_IHOLD, "/ 31")
        tmc_diag()
    idle_since = ticks_ms()
    next_keep  = ticks_add(ticks_ms(), KEEPALIVE_MS)
    next_house = ticks_ms()

    pb_until   = None            # ms, Ende des laufenden Weckimpulses
    pb_next    = ticks_add(ticks_ms(), PB_INTERVAL_MS)
    pb_step_at = 0               # us, naechster Schritt im Impuls
    pb_count   = 0               # Schritte in der aktuellen Richtung
    pb_dir     = 1
    pb_net     = 0               # Bilanz, wird am Ende ausgeglichen

    while True:
        # ---- Schritt ausgeben --------------------------------------------
        if state == PAN:
            now_us = ticks_us()
            if ticks_diff(now_us, next_step) >= 0:
                STEP.value(1)
                sleep_us(STEP_PULSE_US)
                STEP.value(0)
                pos_steps += direction

                steps_done += 1
                if steps_done >= steps_target:
                    if auto_record and recording:
                        state = TRAIL
                        phase_until = ticks_add(ticks_ms(), TRAIL_MS)
                        driver_off()
                    else:
                        stop_motion()
                    push_status(True)
                else:
                    delay_cur = ramped_delay()

                nxt = ticks_add(next_step, int(delay_cur))
                # zu weit hinterher? dann neu aufsetzen statt aufzuholen
                if ticks_diff(nxt, now_us) < -5000:
                    nxt = ticks_add(now_us, int(delay_cur))
                next_step = nxt

        # ---- Weckimpuls fuer die Powerbank -------------------------------
        elif pb_until is not None:
            nu = ticks_us()
            if ticks_diff(nu, pb_step_at) >= 0:
                DIR.value(1 if pb_dir > 0 else 0)
                STEP.value(1)
                sleep_us(STEP_PULSE_US)
                STEP.value(0)
                pb_net += pb_dir
                pb_count += 1
                if pb_count >= PB_AMPLITUDE:
                    pb_count = 0
                    pb_dir = -pb_dir
                pb_step_at = ticks_add(nu, PB_STEP_US)

        # ---- alles Langsame, alle 20 ms ----------------------------------
        now = ticks_ms()
        if ticks_diff(now, next_house) < 0:
            continue
        next_house = ticks_add(now, 20)

        # eingegangene Befehle
        while link.queue:
            handle(link.queue.pop(0))

        # Shutter-Impuls beenden
        if trig_off_at is not None and ticks_diff(now, trig_off_at) >= 0:
            TRIG.value(0)
            trig_off_at = None
            next_keep = ticks_add(now, KEEPALIVE_MS)

        # Phasenwechsel der Automatik
        if state == LEAD and ticks_diff(now, phase_until) >= 0:
            state = PAN
            driver_on()
            next_step = ticks_us()
            push_status(True)
        elif state == TRAIL and ticks_diff(now, phase_until) >= 0:
            if recording:
                shutter_press()
            stop_motion()
            push_status(True)

        # Leerlauf: Treiber stromlos
        if state == IDLE and not HOLD_WHEN_IDLE and EN.value() == 0:
            if ticks_diff(now, ticks_add(idle_since, IDLE_OFF_MS)) >= 0:
                EN.value(1)

        # Treiberregister auffrischen, nur im Stillstand
        if state == IDLE and ticks_diff(now, next_tmc) >= 0:
            tmc_setup()
            next_tmc = ticks_add(now, TMC_REFRESH_MS)

        # Weckimpuls starten und beenden
        if PB_WAKE and state == IDLE and (PB_WHEN_RECORDING or not recording):
            if pb_until is None:
                if ticks_diff(now, pb_next) >= 0:
                    driver_on()
                    pb_until   = ticks_add(now, PB_BURST_MS)
                    pb_step_at = ticks_us()
                    pb_count   = 0
                    pb_dir     = 1
                    pb_net     = 0
            elif ticks_diff(now, pb_until) >= 0:
                # Rest zurueckfahren, damit die Position exakt bleibt
                while pb_net != 0:
                    back = -1 if pb_net > 0 else 1
                    DIR.value(1 if back > 0 else 0)
                    STEP.value(1)
                    sleep_us(STEP_PULSE_US)
                    STEP.value(0)
                    pb_net += back
                    sleep_us(PB_STEP_US)
                DIR.value(1 if direction > 0 else 0)
                pb_until = None
                pb_next  = ticks_add(now, PB_INTERVAL_MS)
        elif pb_until is not None:
            pb_until = None

        # Keepalive, damit die Kamera-App nicht einschlaeft
        if state == IDLE and not recording and ticks_diff(now, next_keep) >= 0:
            shutter_keepalive()
            next_keep = ticks_add(now, KEEPALIVE_MS)

        if link.connected:
            push_status()


try:
    run()
except KeyboardInterrupt:
    EN.value(1)
    TRIG.value(0)
    print("gestoppt")
