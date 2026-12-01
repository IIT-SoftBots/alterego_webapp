// Keep a text on ONE line: shrink its font size until it fits its box (John, 2026-12-01).
// fitOneLine(root, selector, minPx): every match under root. The CSS size is the largest one used.
export function fitOneLine(root, selector, minPx = 14) {
    (root || document).querySelectorAll(selector).forEach(el => {
        el.style.fontSize = '';                       // back to the CSS size
        el.style.whiteSpace = 'nowrap';
        if (!el.clientWidth) return;                  // hidden: try again next time
        let size = parseFloat(getComputedStyle(el).fontSize);
        while (el.scrollWidth > el.clientWidth + 1 && size > minPx) {
            size -= 1;
            el.style.fontSize = size + 'px';
        }
        if (el.scrollWidth > el.clientWidth + 1) { el.style.overflow = 'hidden'; el.style.textOverflow = 'ellipsis'; }
    });
}
