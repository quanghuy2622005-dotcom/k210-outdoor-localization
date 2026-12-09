from pathlib import Path
import re, shutil, subprocess, sys, zipfile

HERE = Path(__file__).resolve().parent
TEMPLATE = Path(sys.argv[1])
WORK = HERE / 'build'; WORK.mkdir(exist_ok=True)
OUT = HERE / (sys.argv[2] if len(sys.argv) > 2 else 'Bai_bao_Tu_dinh_vi_ngoai_troi_K210_IMU.docx')
COLW = (11906 - 2 * 907 - 227) // 2

subprocess.run(['pandoc', str(HERE / 'paper.md'), '-f', 'markdown', '-t', 'docx', '-o', str(WORK / 'pandoc.docx'),
                '--resource-path', str(HERE)], check=True)
pz = zipfile.ZipFile(WORK / 'pandoc.docx'); tz = zipfile.ZipFile(TEMPLATE)
pdoc = pz.read('word/document.xml').decode('utf-8')
tdoc = tz.read('word/document.xml').decode('utf-8')


troot = re.search(r'<w:document[^>]*>', tdoc).group(0)
tbody = tdoc[tdoc.index('<w:body>'):]
sect_first = [s for s in re.findall(r'<w:sectPr\b.*?</w:sectPr>', tbody, re.S) if 'headerReference' in s][0]
sect_last = re.findall(r'<w:sectPr\b.*?</w:sectPr>', tbody, re.S)[-1]
proot = re.search(r'<w:document[^>]*>', pdoc).group(0)
for decl in re.findall(r'xmlns:(\w+)="([^"]+)"', proot):
    if 'xmlns:%s=' % decl[0] not in troot:
        troot = troot[:-1] + ' xmlns:%s="%s">' % decl

body = pdoc[pdoc.index('<w:body>') + 8: pdoc.rindex('<w:sectPr')]
body = re.sub(r'\s+/>', '/>', body)
body = re.sub(r'>\s*\n\s*<', '><', body)


prels = pz.read('word/_rels/document.xml.rels').decode('utf-8')
images = {}
for rel in re.findall(r'<Relationship\b[^>]*>', prels):
    if '/relationships/image"' not in rel:
        continue
    rid = re.search(r'Id="([^"]+)"', rel).group(1); target = re.search(r'Target="([^"]+)"', rel).group(1)
    new = 'rIdK210img%d' % (len(images) + 1)
    images[rid] = (new, target, 'media/k210_%d%s' % (len(images) + 1, Path(target).suffix))
    body = body.replace('r:embed="%s"' % rid, 'r:embed="%s"' % new)


def set_style(p, style):
    p = re.sub(r'<w:pStyle w:val="[^"]*"/>', '', p, count=1)
    if '<w:pPr>' in p:
        return p.replace('<w:pPr>', '<w:pPr><w:pStyle w:val="%s"/>' % style, 1)
    return re.sub(r'^<w:p( [^>]*)?>', lambda m: m.group(0) + '<w:pPr><w:pStyle w:val="%s"/></w:pPr>' % style, p, count=1)

def ptext(p):
    return ''.join(re.findall(r'<w:t(?: [^>]*)?>([^<]*)</w:t>', p))

STYLE_MAP = {'Heading1': 'IOPH1', 'Heading2': 'IOPH2', 'Heading3': 'IOPH3', 'BodyText': 'IOPText',
             'FirstParagraph': 'IOPText'}
BULLET_PPR = ('<w:pPr><w:pStyle w:val="IOPText"/><w:numPr><w:ilvl w:val="0"/><w:numId w:val="3"/></w:numPr>'
              '<w:tabs><w:tab w:val="left" w:pos="567"/></w:tabs><w:ind w:left="0" w:firstLine="284"/></w:pPr>')

def eq_table(p, num):
    math = re.search(r'<m:oMathPara>.*</m:oMathPara>', p, re.S).group(0)
    c1, c2 = COLW - 520, 520
    cell = lambda w, inner: ('<w:tc><w:tcPr><w:tcW w:w="%d" w:type="dxa"/><w:vAlign w:val="center"/></w:tcPr>%s</w:tc>' % (w, inner))
    return ('<w:tbl><w:tblPr><w:tblW w:w="%d" w:type="dxa"/><w:tblLayout w:type="fixed"/>'
            '<w:tblBorders><w:top w:val="nil"/><w:left w:val="nil"/><w:bottom w:val="nil"/><w:right w:val="nil"/>'
            '<w:insideH w:val="nil"/><w:insideV w:val="nil"/></w:tblBorders>'
            '<w:tblCellMar><w:left w:w="0" w:type="dxa"/><w:right w:w="0" w:type="dxa"/></w:tblCellMar></w:tblPr>'
            '<w:tblGrid><w:gridCol w:w="%d"/><w:gridCol w:w="%d"/></w:tblGrid><w:tr>' % (COLW, c1, c2)
            + cell(c1, '<w:p><w:pPr><w:pStyle w:val="IOPEq"/><w:jc w:val="center"/></w:pPr>%s</w:p>' % math)
            + cell(c2, '<w:p><w:pPr><w:pStyle w:val="IOPEq"/><w:jc w:val="right"/></w:pPr><w:r><w:t>(%s)</w:t></w:r></w:p>' % num)
            + '</w:tr></w:tbl>')

def fix_paragraph(p):
    st = (re.findall(r'<w:pStyle w:val="([^"]+)"/>', p) or [''])[0]
    txt = ptext(p)
    if txt.strip() == 'SECTIONBREAK':
        return '<w:p><w:pPr><w:pStyle w:val="IOPAbsText"/>%s</w:pPr></w:p>' % sect_first
    m = re.search(r'EQNO\((\d+)\)', txt)
    if m and '<m:oMathPara>' in p:
        return eq_table(p, m.group(1))
    if st == 'IOPBullet':
        inner = re.sub(r'^<w:p( [^>]*)?>(<w:pPr>.*?</w:pPr>)?', '', p, count=1, flags=re.S)
        return '<w:p>' + BULLET_PPR + inner
    if '<w:drawing>' in p:
        return set_style(p, 'IOPFigure')
    if st == 'IOPCaption':
        p = set_style(p, 'IOPCaption')
        if txt.startswith('Bảng'):
            p = add_keep(p)
        return p
    if st in STYLE_MAP:
        p = set_style(p, STYLE_MAP[st])
        if st.startswith('Heading'):
            p = add_keep(p)
        return p
    if st == 'IOPAbsText':
        return p.replace('<w:pStyle w:val="IOPAbsText"/>', '<w:pStyle w:val="IOPAbsText"/><w:ind w:right="-78"/><w:jc w:val="both"/>', 1)
    return p

def add_keep(p):
    if '<w:keepNext/>' in p: return p
    m = re.search(r'<w:pStyle [^>]*/>', p)
    if m: return p[:m.end()] + '<w:keepNext/><w:keepLines/>' + p[m.end():]
    return p.replace('<w:pPr>', '<w:pPr><w:keepNext/><w:keepLines/>', 1)


def fix_table(t):
    is_algo = 'Thuật toán 1' in ptext(t)
    t = re.sub(r'<w:tblStyle w:val="[^"]*"/>', '<w:tblStyle w:val="LiBang"/>', t, count=1)
    t = re.sub(r'<w:tblW [^>]*/>', '<w:tblW w:w="5000" w:type="pct"/>', t, count=1)
    if is_algo:
        t = t.replace('<w:tblPr>', '<w:tblPr><w:tblBorders><w:top w:val="single" w:sz="8" w:space="0" w:color="auto"/>'
                      '<w:left w:val="nil"/><w:bottom w:val="single" w:sz="8" w:space="0" w:color="auto"/><w:right w:val="nil"/>'
                      '<w:insideH w:val="nil"/><w:insideV w:val="nil"/></w:tblBorders>', 1)
    def cellp(m):
        p = m.group(0)
        p = re.sub(r'<w:pStyle w:val="[^"]*"/>', '', p)
        p = set_style(p, 'IOPAlgo' if is_algo else 'IOPTableCell')
        return p
    t = re.sub(r'<w:p\b[^>]*>.*?</w:p>', cellp, t, flags=re.S)
    if not is_algo:
        rows = [re.findall(r'<w:tc>.*?</w:tc>', r, re.S) for r in re.findall(r'<w:tr\b.*?</w:tr>', t, re.S)]
        ncol = max(len(r) for r in rows)
        CH, PAD = 80, 150
        minw, want = [], []
        for c in range(ncol):
            texts = [ptext(r[c]) for r in rows if len(r) > c]
            longest_word = max((len(w) for s in texts for w in s.split()), default=1)
            longest = max((len(s) for s in texts), default=1)
            minw.append(PAD + CH * longest_word); want.append(PAD + CH * max(longest_word, min(longest, 40)))
        if sum(want) <= COLW:
            widths = [w * COLW / sum(want) for w in want]
        elif sum(minw) <= COLW:
            flex = [w - m for w, m in zip(want, minw)]
            widths = [m + (COLW - sum(minw)) * f / sum(flex) for m, f in zip(minw, flex)]
        else:
            widths = [m * COLW / sum(minw) for m in minw]
        widths = [int(w) for w in widths]
        widths[-1] = COLW - sum(widths[:-1])
        t = re.sub(r'<w:tblGrid>.*?</w:tblGrid>', '<w:tblGrid>' + ''.join('<w:gridCol w:w="%d"/>' % w for w in widths) + '</w:tblGrid>', t, count=1, flags=re.S)
        t = re.sub(r'<w:tblW [^>]*/>', '<w:tblW w:w="%d" w:type="dxa"/>' % COLW, t, count=1)
        t = t.replace('<w:tblPr>', '<w:tblPr><w:tblLayout w:type="fixed"/>', 1) if '<w:tblLayout' not in t else t
        t = re.sub(r'(<w:tblLook [^>]*/>)', '<w:tblCellMar><w:left w:w="57" w:type="dxa"/><w:right w:w="57" w:type="dxa"/></w:tblCellMar>' + r'\1', t, count=1)
        def tcw(row):
            cells = re.findall(r'<w:tc>.*?</w:tc>', row.group(0), re.S); out = row.group(0)
            for c, cell in enumerate(cells):
                new = re.sub(r'<w:tcW [^>]*/>', '', cell)
                new = new.replace('<w:tcPr>', '<w:tcPr><w:tcW w:w="%d" w:type="dxa"/>' % widths[c], 1) if '<w:tcPr>' in new \
                    else new.replace('<w:tc>', '<w:tc><w:tcPr><w:tcW w:w="%d" w:type="dxa"/></w:tcPr>' % widths[c], 1)
                out = out.replace(cell, new, 1)
            return out
        t = re.sub(r'<w:tr\b.*?</w:tr>', tcw, t, flags=re.S)
    if not is_algo:
        first = re.search(r'<w:tr\b.*?</w:tr>', t, re.S)
        if first:
            row = first.group(0)
            row2 = re.sub(r'<w:r>(?!<w:rPr>)', '<w:r><w:rPr><w:b/></w:rPr>', row)
            row2 = row2.replace('<w:rPr>', '<w:rPr><w:b/>').replace('<w:b/><w:b/>', '<w:b/>')
            t = t.replace(row, row2, 1)
    if not is_algo:
        rows = re.findall(r'<w:tr\b.*?</w:tr>', t, re.S)
        for row in rows[:-1]:
            t = t.replace(row, re.sub(r'<w:p\b[^>]*>.*?</w:p>', lambda m: add_keep(m.group(0)), row, flags=re.S), 1)
    return t

parts = re.findall(r'<w:tbl>.*?</w:tbl>|<w:bookmark(?:Start|End)[^>]*/>|<w:p\b[^>]*/>|<w:p\b[^>]*>.*?</w:p>', body, re.S)
new_body = []
for part in parts:
    if part.startswith('<w:p'):
        m = re.fullmatch(r'EQNO\((\d+)\)', ptext(part).strip())
        if m:
            k = len(new_body) - 1
            while not new_body[k].startswith('<w:p'):
                k -= 1
            assert '<m:oMathPara>' in new_body[k], 'EQNO without equation'
            new_body[k] = eq_table(new_body[k], m.group(1))
            continue
        new_body.append(fix_paragraph(part))
    elif part.startswith('<w:tbl>'):
        new_body.append(fix_table(part))
    else:
        new_body.append(part)
document = ('<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n' + troot + '<w:body>' + ''.join(new_body)
            + sect_last + '</w:body></w:document>')
assert 'EQNO' not in document and 'SECTIONBREAK' not in document


styles = tz.read('word/styles.xml').decode('utf-8')
extra = ''.join([
    '<w:style w:type="paragraph" w:customStyle="1" w:styleId="IOPCaption"><w:name w:val="IOPCaption"/><w:basedOn w:val="Binhthng"/><w:qFormat/>'
    '<w:pPr><w:spacing w:before="60" w:after="160"/><w:jc w:val="both"/></w:pPr><w:rPr><w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr></w:style>',
    '<w:style w:type="paragraph" w:customStyle="1" w:styleId="IOPFigure"><w:name w:val="IOPFigure"/><w:basedOn w:val="Binhthng"/><w:qFormat/>'
    '<w:pPr><w:keepNext/><w:spacing w:before="160" w:after="40"/><w:jc w:val="center"/></w:pPr></w:style>',
    '<w:style w:type="paragraph" w:customStyle="1" w:styleId="IOPEq"><w:name w:val="IOPEq"/><w:basedOn w:val="Binhthng"/>'
    '<w:pPr><w:spacing w:before="60" w:after="60"/></w:pPr><w:rPr><w:sz w:val="20"/><w:szCs w:val="20"/></w:rPr></w:style>',
    '<w:style w:type="paragraph" w:customStyle="1" w:styleId="IOPTableCell"><w:name w:val="IOPTableCell"/><w:basedOn w:val="Binhthng"/>'
    '<w:pPr><w:spacing w:before="20" w:after="20"/><w:jc w:val="center"/></w:pPr><w:rPr><w:sz w:val="16"/><w:szCs w:val="16"/></w:rPr></w:style>',
    '<w:style w:type="paragraph" w:customStyle="1" w:styleId="IOPAlgo"><w:name w:val="IOPAlgo"/><w:basedOn w:val="Binhthng"/>'
    '<w:pPr><w:spacing w:before="10" w:after="10"/></w:pPr><w:rPr><w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr></w:style>'])
styles = styles if 'w:styleId="IOPCaption"' in styles else styles.replace('</w:styles>', extra + '</w:styles>')


trels = tz.read('word/_rels/document.xml.rels').decode('utf-8')
trels = re.sub(r'<Relationship [^>]*Type="[^"]+/(image|package|oleObject)"[^>]*/>', '', trels)
trels = trels.replace('</Relationships>', ''.join(
    '<Relationship Id="%s" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="%s"/>' % (new, dst)
    for new, src, dst in images.values()) + '</Relationships>')


tmp = OUT.with_suffix('.tmp.docx')
with zipfile.ZipFile(tmp, 'w', zipfile.ZIP_DEFLATED) as z:
    for item in tz.infolist():
        n = item.filename
        if n.endswith('/') or n.startswith('word/media/') or n.startswith('word/embeddings/'):
            continue
        data = tz.read(n)
        if n == 'word/document.xml': data = document.encode('utf-8')
        elif n == 'word/_rels/document.xml.rels': data = trels.encode('utf-8')
        elif n == 'word/styles.xml': data = styles.encode('utf-8')
        elif n == 'word/header2.xml': data = data.decode('utf-8').replace('Author et al', 'T-T Han et al').encode('utf-8')
        elif n == 'docProps/core.xml':
            s = data.decode('utf-8')
            s = re.sub(r'<dc:title>.*?</dc:title>|<dc:title/>', '<dc:title>Tự định vị tầm xa ngoài trời từ mốc bản đồ vệ tinh với IMU trên K210</dc:title>', s)
            s = re.sub(r'<cp:lastModifiedBy>.*?</cp:lastModifiedBy>', '<cp:lastModifiedBy></cp:lastModifiedBy>', s)
            s = re.sub(r'<dc:creator>.*?</dc:creator>|<dc:creator/>', '<dc:creator></dc:creator>', s)
            data = s.encode('utf-8')
        if n.endswith('.xml') and n.startswith('word/') and n != 'word/numbering.xml':
            s = data.decode('utf-8')
            for f in ('Calibri Light', 'Calibri', 'Cambria', 'Tinos'): s = s.replace('"%s"' % f, '"Times New Roman"')
            data = s.encode('utf-8')
        z.writestr(n, data)
    for new, src, dst in images.values():
        z.writestr('word/' + dst, pz.read('word/' + src))
shutil.move(tmp, OUT)
print('Wrote', OUT, '| images:', len(images), '| equations:', document.count('IOPEq') // 2)
