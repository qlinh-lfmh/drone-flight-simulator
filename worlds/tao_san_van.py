# Tạo ảnh hoa văn cho sàn world n02_san_van.sdf (sàn có vân cho optical flow, yêu cầu của N01)
# Chạy: python3 tao_san_van.py  -> ra file san_van.png cùng thư mục
import os
import numpy as np
from PIL import Image

SIZE = 2048      # ảnh 2048x2048, dán lên sàn 20x20 m -> 1 điểm ảnh khoảng 1 cm
SQUARES = 10000  # số ô vuông đen rải lên nền trắng, khoảng 40% diện tích là đen

# cố định seed để lần nào chạy cũng ra đúng 1 ảnh
rng = np.random.default_rng(2026)
img = np.full((SIZE, SIZE), 255, dtype=np.uint8)

# ô vuông to nhỏ ngẫu nhiên 4-24 điểm ảnh (4-24 cm), không xếp đều như bàn cờ
# vì hoa văn lặp lại thì optical flow dễ bám nhầm sang ô bên cạnh
for _ in range(SQUARES):
    s = rng.integers(4, 25)
    x = rng.integers(0, SIZE - s)
    y = rng.integers(0, SIZE - s)
    img[y:y + s, x:x + s] = 0

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "san_van.png")
Image.fromarray(img).save(out)
print("đã lưu", out, "- tỉ lệ điểm đen:", round((img == 0).mean() * 100), "%")
