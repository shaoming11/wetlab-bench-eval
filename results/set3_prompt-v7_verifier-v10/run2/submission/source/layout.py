from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'submission'
LIB = ROOT / 'library'
SHOULDER = {'transfer': (-323., 185.), 'pourer': (300., 185.)}
BASE_Z = 28.4
GRIP_H = 38.
PICK = (-95., 340., 91.)
CAR = (-95., 395.)
SCALE = (0., 205., 84.)
RACK = [(14., 326., 79.), (87., 417., 79.), (175., 481., 79.)]
STAGE = (79., 124.)
FLASK = (79., -2., 27.)
FUNNEL = (*FLASK[:2], FLASK[2] + 148. - 41.)
OPEN, CLOSED = .49, 0.
