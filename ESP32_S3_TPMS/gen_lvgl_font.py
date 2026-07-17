#!/usr/bin/env python3
"""Genere une police LVGL 8 (format lv_font_fmt_txt, bpp 4, non compresse)
a partir d'un TTF, pour un petit jeu de caracteres. Equivalent minimal de
lv_font_conv --bpp 4 --format lvgl --no-compress."""
import sys
from PIL import Image, ImageDraw, ImageFont

def gen(ttf_path, size, charset, cname, out_path):
    font = ImageFont.truetype(ttf_path, size)
    ascent, descent = font.getmetrics()

    cps = sorted(set(ord(c) for c in charset))
    pad = size * 2
    canvas_size = size * 5

    glyphs = []  # (cp, adv16, box_w, box_h, ofs_x, ofs_y, packed_bytes)
    for cp in cps:
        ch = chr(cp)
        adv = font.getlength(ch)
        img = Image.new("L", (canvas_size, canvas_size), 0)
        d = ImageDraw.Draw(img)
        baseline = pad + ascent  # on dessine avec anchor "ls" = left/baseline
        d.text((pad, baseline), ch, font=font, fill=255, anchor="ls")
        bbox = img.getbbox()
        if bbox is None:
            glyphs.append((cp, round(adv * 16), 0, 0, 0, 0, b""))
            continue
        x0, y0, x1, y1 = bbox
        crop = img.crop(bbox)
        w, h = crop.size
        px = list(crop.getdata())
        # 4 bpp : 2 pixels par octet, quartet de poids fort en premier,
        # lignes accolees sans padding, l'octet final du glyphe est cale.
        bits = []
        for v in px:
            bits.append(min(15, (v * 15 + 127) // 255))
        if len(bits) % 2:
            bits.append(0)
        packed = bytes((bits[i] << 4) | bits[i + 1] for i in range(0, len(bits), 2))
        ofs_x = x0 - pad
        ofs_y = baseline - y1  # bas de la bbox par rapport a la ligne de base (y vers le haut)
        glyphs.append((cp, round(adv * 16), w, h, ofs_x, ofs_y, packed))

    # Tables
    bitmap_parts, dsc_parts = [], []
    dsc_parts.append("    {.bitmap_index = 0, .adv_w = 0, .box_w = 0, .box_h = 0, .ofs_x = 0, .ofs_y = 0} /* id 0 reserve */")
    index = 0
    for cp, adv16, w, h, ox, oy, packed in glyphs:
        if packed:
            hexs = ", ".join(f"0x{b:02x}" for b in packed)
            bitmap_parts.append(f"    /* U+{cp:04X} \"{chr(cp) if cp != 0x22 else 'quote'}\" */\n    {hexs},")
        dsc_parts.append(f"    {{.bitmap_index = {index}, .adv_w = {adv16}, .box_w = {w}, .box_h = {h}, .ofs_x = {ox}, .ofs_y = {oy}}} /* U+{cp:04X} */")
        index += len(packed)

    range_start = cps[0]
    range_length = cps[-1] - cps[0] + 1
    unicode_list = ", ".join(f"0x{cp - range_start:x}" for cp in cps)
    line_height = ascent + descent
    max_h = max((g[3] for g in glyphs), default=0)

    c = f"""/*******************************************************************************
 * Police generee automatiquement pour ce projet (voir gen_lvgl_font.py)
 * Source : Montserrat Medium (celle des polices integrees a LVGL)
 * Taille {size} px, bpp 4, caracteres : {repr(''.join(chr(c) for c in cps))}
 ******************************************************************************/
#include "lvgl.h"

#ifndef {cname.upper()}
#define {cname.upper()} 1
#endif

#if {cname.upper()}

/*-----------------
 *    BITMAPS
 *----------------*/
static LV_ATTRIBUTE_LARGE_CONST const uint8_t glyph_bitmap[] = {{
{chr(10).join(bitmap_parts)}
}};

/*---------------------
 *  GLYPH DESCRIPTION
 *--------------------*/
static const lv_font_fmt_txt_glyph_dsc_t glyph_dsc[] = {{
{("," + chr(10)).join(dsc_parts)}
}};

/*---------------------
 *  CHARACTER MAPPING
 *--------------------*/
static const uint16_t unicode_list_0[] = {{
    {unicode_list}
}};

static const lv_font_fmt_txt_cmap_t cmaps[] = {{
    {{
        .range_start = {range_start}, .range_length = {range_length}, .glyph_id_start = 1,
        .unicode_list = unicode_list_0, .glyph_id_ofs_list = NULL, .list_length = {len(cps)},
        .type = LV_FONT_FMT_TXT_CMAP_SPARSE_TINY
    }}
}};

/*--------------------
 *  ALL CUSTOM DATA
 *--------------------*/
#if LVGL_VERSION_MAJOR >= 8
static lv_font_fmt_txt_glyph_cache_t cache;
#endif
static const lv_font_fmt_txt_dsc_t font_dsc = {{
    .glyph_bitmap = glyph_bitmap,
    .glyph_dsc = glyph_dsc,
    .cmaps = cmaps,
    .kern_dsc = NULL,
    .kern_scale = 0,
    .cmap_num = 1,
    .bpp = 4,
    .kern_classes = 0,
    .bitmap_format = 0,
#if LVGL_VERSION_MAJOR >= 8
    .cache = &cache
#endif
}};

/*-----------------
 *  PUBLIC FONT
 *----------------*/
const lv_font_t {cname} = {{
    .get_glyph_dsc = lv_font_get_glyph_dsc_fmt_txt,
    .get_glyph_bitmap = lv_font_get_bitmap_fmt_txt,
    .line_height = {line_height},
    .base_line = {descent},
#if !(LVGL_VERSION_MAJOR == 6 && LVGL_VERSION_MINOR == 0)
    .subpx = LV_FONT_SUBPX_NONE,
#endif
#if LV_VERSION_CHECK(7, 4, 0) || LVGL_VERSION_MAJOR >= 8
    .underline_position = -5,
    .underline_thickness = 2,
#endif
    .dsc = &font_dsc
}};

#endif /* {cname.upper()} */
"""
    with open(out_path, "w") as f:
        f.write(c)
    total = index
    print(f"{out_path}: {len(cps)} glyphes, {total} octets de bitmap, line_height={line_height}, base_line={descent}, max_box_h={max_h}")

    # Apercu ASCII du '2' pour verification visuelle du format
    for cp, adv16, w, h, ox, oy, packed in glyphs:
        if cp == ord('2'):
            nib = []
            for b in packed:
                nib.append(b >> 4); nib.append(b & 0xF)
            art = ""
            step = max(1, h // 18)
            for row in range(0, h, step):
                line = "".join(" .:-=+*#%@"[min(9, nib[row * w + col] * 9 // 15)] for col in range(0, w, 1))
                art += line + "\n"
            print(art)
            break

if __name__ == "__main__":
    # usage : gen_lvgl_font.py B612-Regular.ttf B612Mono-Regular.ttf <dossier de sortie>
    # B612 est la police open-source concue par Airbus pour les ecrans de
    # cockpit (https://github.com/polarsys/b612) : Mono pour les valeurs
    # (largeur fixe, pas de tremblement a chaque rafraichissement),
    # proportionnelle pour les textes.
    b612, b612mono, outdir = sys.argv[1], sys.argv[2], sys.argv[3]
    ascii_deg = "".join(chr(c) for c in range(0x20, 0x7F)) + "°"
    caps = " -.%0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ°"
    gen(b612mono, 76, " -.0123456789", "font_pressure_76", f"{outdir}/font_pressure_76.c")
    gen(b612mono, 44, caps,           "font_value_44",    f"{outdir}/font_value_44.c")
    gen(b612,     28, ascii_deg,      "font_text_28",     f"{outdir}/font_text_28.c")
    gen(b612,     20, ascii_deg,      "font_text_20",     f"{outdir}/font_text_20.c")
    gen(b612,     16, ascii_deg,      "font_text_16",     f"{outdir}/font_text_16.c")
