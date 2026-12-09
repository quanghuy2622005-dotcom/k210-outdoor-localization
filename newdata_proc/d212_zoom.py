import cv2, numpy as np, sys, json
name, ref = sys.argv[1], sys.argv[2]; pts = json.loads(sys.argv[3]); W, Hh = int(sys.argv[4]) if len(sys.argv) > 4 else 260, int(sys.argv[5]) if len(sys.argv) > 5 else 180
im = cv2.imread('d212/%s/ref%s.png' % (name, ref)); tiles = []
for nm, x, y in pts:
    x0, y0 = max(0, x - W // 2), max(0, y - Hh // 2); c = im[y0:y0 + Hh, x0:x0 + W].copy()
    c = cv2.copyMakeBorder(c, 0, Hh - c.shape[0], 0, W - c.shape[1], cv2.BORDER_CONSTANT)
    s = 780 // W; c = cv2.resize(c, (W * s, Hh * s), interpolation=cv2.INTER_NEAREST)
    for k in range(0, W, 20): cv2.line(c, (k * s, 0), (k * s, Hh * s - 1), (90, 90, 90), 1); cv2.putText(c, str(x0 + k), (k * s + 1, 10), 0, .3, (0, 255, 255), 1)
    for k in range(0, Hh, 20): cv2.line(c, (0, k * s), (W * s - 1, k * s), (90, 90, 90), 1); cv2.putText(c, str(y0 + k), (1, k * s + 10), 0, .3, (0, 255, 255), 1)
    cv2.putText(c, nm, (10, 40), 0, 1, (0, 255, 255), 2); tiles.append(c)
while len(tiles) % 2: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite('d212/%s_zoom.jpg' % name, np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)]))
