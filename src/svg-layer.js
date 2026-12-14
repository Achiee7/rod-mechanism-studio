const NS = 'http://www.w3.org/2000/svg';

// Playback and scrubbing draw the same primitives in the same order. Keep the
// live SVG nodes, including keyboard focus, and trim any unused children at end.
export function createSvgLayer() {
  const cursors = new Map();

  function begin(...roots) {
    for (const root of roots) cursors.set(root, root.firstElementChild);
  }

  function svg(tag, attributes = {}, parent) {
    const current = cursors.get(parent);
    let node = current;
    if (!node || node.localName !== tag || (attributes['data-id'] != null && node.getAttribute('data-id') !== String(attributes['data-id']))) {
      node = document.createElementNS(NS, tag);
      if (current) current.replaceWith(node);
      else parent.append(node);
    } else {
      // Remove transient styles and data flags, e.g. a previous overload.
      for (let i = node.attributes.length - 1; i >= 0; i--) {
        const name = node.attributes[i].name;
        if (!Object.hasOwn(attributes, name)) node.removeAttribute(name);
      }
    }
    if (current !== undefined) {
      cursors.set(parent, node.nextElementSibling);
      cursors.set(node, node.firstElementChild);
    }
    for (const key in attributes) {
      const value = String(attributes[key]);
      if (node.getAttribute(key) !== value) node.setAttribute(key, value);
    }
    return node;
  }

  function end() {
    for (let node of cursors.values()) {
      while (node) {
        const next = node.nextElementSibling;
        node.remove();
        node = next;
      }
    }
    cursors.clear();
  }

  function text(node, value) {
    if (node.textContent !== String(value)) node.textContent = value;
    return node;
  }

  const line = (parent, a, b, attrs) => svg('line', { x1:a.x, y1:a.y, x2:b.x, y2:b.y, ...attrs }, parent);
  const circle = (parent, point, r, attrs) => svg('circle', { cx:point.x, cy:point.y, r, ...attrs }, parent);
  const label = (parent, point, value, attrs) => text(svg('text', { x:point.x, y:point.y, ...attrs }, parent), value);
  return { begin, end, svg, line, circle, label, text };
}
