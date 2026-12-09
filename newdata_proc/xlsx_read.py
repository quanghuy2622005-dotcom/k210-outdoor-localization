import zipfile, re
import numpy as np
from xml.etree import ElementTree as ET
NS = {'m': 'http://schemas.openxmlformats.org/spreadsheetml/2006/main'}


def sheets(path):
    z = zipfile.ZipFile(path)
    wb = ET.fromstring(z.read('xl/workbook.xml'))
    rels = ET.fromstring(z.read('xl/_rels/workbook.xml.rels'))
    rid = {r.get('Id'): r.get('Target') for r in rels}
    ss = []
    if 'xl/sharedStrings.xml' in z.namelist():
        for si in ET.fromstring(z.read('xl/sharedStrings.xml')).findall('m:si', NS):
            ss.append(''.join(t.text or '' for t in si.iter('{%s}t' % NS['m'])))
    out = {}
    for s in wb.find('m:sheets', NS):
        tgt = rid[s.get('{http://schemas.openxmlformats.org/officeDocument/2006/relationships}id')]
        tgt = tgt.lstrip('/'); tgt = tgt if tgt.startswith('xl/') else 'xl/' + tgt
        rows = []
        for row in ET.fromstring(z.read(tgt)).iter('{%s}row' % NS['m']):
            r = []
            for c in row.findall('m:c', NS):
                v = c.find('m:v', NS); t = c.get('t')
                if t == 's': r.append(ss[int(v.text)])
                elif t == 'inlineStr': r.append(''.join(x.text or '' for x in c.iter('{%s}t' % NS['m'])))
                else: r.append(float(v.text) if v is not None and v.text not in (None, '') else None)
            rows.append(r)
        out[s.get('name')] = rows
    return out


def table(rows):
    hdr = rows[0]; data = np.array([[np.nan if x is None else x for x in r] for r in rows[1:] if r and isinstance(r[0], float)], float)
    return hdr, data
