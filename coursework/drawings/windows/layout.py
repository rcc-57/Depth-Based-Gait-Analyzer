"""Editable paper geometry in mm. Read the six reviewed sketches, omit their placeholder borders."""
from pathlib import Path
import math
import csv
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]
FIELDS = ['kind', 'x', 'y', 'x2_or_width', 'y2_or_height', 'style', 'label']
MM = 25.4 / 72


def layout(sheet):
    if type(sheet) is not int or not 1 <= sheet <= 6:
        raise ValueError('Sheet number must be 1..6')
    rows = []
    with (ROOT / 'sheets' / f'{sheet:02d}.csv').open(encoding='utf-8-sig', newline='') as f:
        reader = csv.reader(f)
        if next(reader) != FIELDS:
            raise ValueError('Unexpected CSV columns')
        for i, (op, x, y, a, b, style, text) in enumerate(reader, 2):
            x, y, a, b = map(float, [x, y, a, b])
            style = int(style)
            if op not in ('line', 'text', 'circle') or style not in (1, 2):
                raise ValueError(f'Unsupported row {i}')
            if op == 'text' and (not text or b not in (7, 10, 14) or a <= 0):
                raise ValueError(f'Invalid text at {i}')
            if op == 'circle' and (not 0 < a < 100 or b != 0):
                raise ValueError(f'Invalid circle at {i}')
            ends = {'line': (x, y, a, b), 'circle': (x-a,y-a,x+a,y+a),
                    'text': (x, y, x+a, y+b)}[op]
            if any(not 21 <= u <= 835 or not 6 <= v <= 588 or (u > 650 and v < 60)
                   for u, v in (ends[:2], ends[2:])):
                raise ValueError(f'Outside field at {sheet}/{i}: {ends}')
            rows.append((op, x, y, a, b, style, text))
    counts = Counter(row[0] for row in rows)
    if counts['text'] < 10 or counts['line'] < 15 or len(rows) > 4000:
        raise ValueError(f'Unexpected drawing size: {counts}')
    return rows


def extract(page):
    def point(p):
        return round(p[0]*MM, 3), round(594-p[1]*MM, 3)
    seen = set()
    for obj in page.get_drawings():
        r = obj['rect']
        if r.y0*MM < 21 or r.y1*MM > 533:
            continue
        style = 1 if (obj['width'] or 0)*MM >= .65 else 2
        items = obj['items']
        if len(items) == 4 and all(k[0]=='c' for k in items) and abs(r.height-r.width)<.1:
            cx,cy=point((r.tl+r.br)*.5)
            yield ('circle',cx,cy,round(r.width*MM/2,3),0,1,'')
            continue
        for kind, *coords in items:
            if kind == 'l':
                pts = coords
            elif kind == 're':
                rc = coords[0]
                pts = [rc.tl,rc.tr,rc.br,rc.bl,rc.tl]
            elif kind == 'c':
                p,q,u,v=coords
                pts = []
                count = 12 if r.width*MM > 50 else 6
                for i in range(count+1):
                    t=i/count
                    pts.append(p*((1-t)**3)+q*(3*t*(1-t)**2)+u*(3*t*t*(1-t))+v*(t**3))
            else:
                raise ValueError(kind)
            pts = list(map(point,pts))
            for a,b in zip(pts,pts[1:]):
                key=tuple(sorted((a,b)))
                if math.dist(a,b)>.005 and key not in seen:
                    seen.add(key)
                    yield ('line',*a,*b,style,'')
    for block in page.get_text('dict',flags=0)['blocks']:
        for line in block.get('lines',[]):
            for s in line['spans']:
                x,y = point(s['origin'])
                if y < 12 or (x>=650 and y<61):
                    continue
                txt = s['text'].replace('\xa0',' ').replace('\xad','-').strip()
                if not txt:
                    continue
                width=round((s['bbox'][2]-s['bbox'][0])*MM,3)
                ht=14 if s['size']*MM>=17 else 10 if s['size']*MM>=12.5 else 7
                yield ('text',x,y,width,ht,1 if s['flags'] & 16 else 2,txt)


if __name__ == '__main__':
    import sys
    if '--extract' in sys.argv:
        import pymupdf
        dest=ROOT / 'sheets'
        dest.mkdir(exist_ok=True)
        with pymupdf.open(ROOT/'A1_6_review.pdf') as pdf:
            if len(pdf)!=6: raise ValueError('Expected six sheets')
            for n,page in enumerate(pdf,1):
                with (dest/f'{n:02d}.csv').open('x',encoding='utf-8-sig',newline='') as f:
                    writer=csv.writer(f,lineterminator='\n')
                    writer.writerow(FIELDS)
                    writer.writerows(extract(page))
    for n in range(1,7):
        print(n, Counter(row[0] for row in layout(n)))
