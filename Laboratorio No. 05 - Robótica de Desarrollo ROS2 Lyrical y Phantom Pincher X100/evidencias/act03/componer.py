"""Compone capa_modelo.png (aclarada) y capa_notas.png en diagrama.png."""
import sys
from PIL import Image

d = sys.argv[1]
a = Image.open(f'{d}/capa_modelo.png').convert('RGBA')
a = Image.blend(a, Image.new('RGBA', a.size, (255, 255, 255, 255)), 0.35)
b = Image.open(f'{d}/capa_notas.png').convert('RGBA')
Image.alpha_composite(a, b).convert('RGB').save(sys.argv[2])
