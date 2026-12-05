#!/bin/bash
# Rebuild index.html from the section files in src/ (edit those, not index.html).
cd "$(dirname "$0")" && cat src/00_head.html src/10_intro.html src/12_sheet.html src/14_cost.html src/16_idea.html src/20_grasp.html src/30_pins.html src/35_locks.html src/40_draw.html src/50_parts.html src/60_bomfull.html src/70_open.html src/90_foot.html > index.html
