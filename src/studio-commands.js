// Search actual controls so commands stay in sync with the current workspace.
// A collapsed tree may be unmounted. Its owner can supply the same rows on demand.
/**
 * @param {HTMLElement | null} studio
 * @param {() => Array<{name: string, keywords: string, action: () => void}>} [collapsedItems]
 */
export function setupCommands(studio, collapsedItems) {
  const trigger = studio.querySelector('.find-command');
  const dialog = document.createElement('dialog');
  dialog.className = 'command-finder';
  dialog.setAttribute('aria-label', 'Find a command');
  dialog.innerHTML = `
    <div class="finder-field">
      <input type="search" role="combobox" aria-label="Find a command" placeholder="Find a tool, project action or component"
        autocomplete="off" spellcheck="false" aria-expanded="true" aria-controls="command-results" autofocus>
      <button type="button" aria-label="Close command search">Esc</button>
    </div>
    <div id="command-results" role="listbox" aria-label="Available commands"></div>
    <p class="finder-empty" role="status" hidden>No matches in this workspace.</p>`;
  document.body.append(dialog);
  const input = dialog.querySelector('input');
  const list = dialog.querySelector('[role=listbox]');
  const empty = dialog.querySelector('.finder-empty');
  let commands = [], matches = [], index = -1;
  function highlight(next) {
    list.children[index]?.setAttribute('aria-selected', 'false');
    index = next;
    const active = list.children[index];
    if (!active) {
      input.removeAttribute('aria-activedescendant');
      return;
    }
    active.setAttribute('aria-selected', 'true');
    input.setAttribute('aria-activedescendant', active.id);
    active.scrollIntoView({block:'nearest'});
  }
  function choose(i) {
    const match = matches[i];
    if (!match) return;
    if (match.button && (!match.button.isConnected || match.button.disabled)) return;
    dialog.close();
    if (match.action) match.action();
    else match.button.click();
  }
  function render() {
    const query = input.value.toLowerCase().trim();
    const words = query.split(/\s+/);
    const rank = item => item.name.toLowerCase()===query ? 0
      : item.name.toLowerCase().startsWith(query) ? 1 : item.name.toLowerCase().includes(query) ? 2 : 3;
    matches = commands.filter(item => (query || !item.component) && words.every(word => item.search.includes(word)));
    if (query) matches.sort((a,b)=>rank(a)-rank(b));
    list.replaceChildren(...matches.map(({button, name, group}, i) => {
      const row = document.createElement('div');
      row.id = 'command-' + i;
      row.setAttribute('role','option');
      row.setAttribute('aria-selected','false');
      const icon = button?.querySelector('svg')?.cloneNode(true);
      const caption = document.createElement('small');
      caption.textContent = group;
      if (icon) row.append(icon);
      const label = document.createElement('span');
      label.textContent = name;
      label.title = name;
      row.append(label, caption);
      row.onclick = () => choose(i);
      return row;
    }));
    empty.hidden = matches.length > 0;
    highlight(matches.length ? 0 : -1);
  }
  function open() {
    if (dialog.open || document.querySelector('dialog[open], [role="dialog"][aria-modal="true"], .modal-backdrop')) return;
    commands = [];
    for (const button of studio.querySelectorAll('.ribbon-tool, .tab, .sub-actions button, .zoom button, .sp-canvas-view button, .main-menu > button, .model-tree-panel details button, .sp-component-tree details button')) {
      const section = button.closest('[role=group]');
      const tree = button.closest('.model-tree-panel, .sp-component-tree');
      if (button.disabled || button.hidden || section?.hidden || getComputedStyle(button).display === 'none') continue;
      const name = button.getAttribute('aria-label') || button.textContent.trim() || button.title;
      const group = tree ? 'Model tree' : section?.getAttribute('aria-label') || (button.matches('.tab') ? 'Workspace' : button.closest('.zoom, .sp-canvas-view') ? 'View' : 'Project');
      const keywords = [button.dataset.keywords, tree && button.textContent, tree && button.dataset.pick].join(' ');
      commands.push({button, name, group, component:!!tree, search:[name, group, keywords].join(' ').toLowerCase()});
    }
    for (const {name, keywords, action} of collapsedItems?.() ?? []) {
      const group = 'Model tree';
      commands.push({name, group, action, component:true, search:[name, group, keywords].join(' ').toLowerCase()});
    }
    input.value = '';
    dialog.showModal();
    render();
  }
  function key(event) {
    if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 'k') {
      event.preventDefault();
      event.stopPropagation();
      open();
    } else if (dialog.open) {
      event.stopPropagation();
      if (event.key === 'Escape') {
        event.preventDefault();
        dialog.close();
      } else if (event.key === 'Enter' && event.target === input && !event.isComposing) {
        event.preventDefault();
        choose(index);
      } else if (matches.length && ['ArrowDown','ArrowUp'].includes(event.key)) {
        event.preventDefault();
        highlight((index + (event.key === 'ArrowDown' ? 1 : -1) + matches.length) % matches.length);
      }
    }
  }
  input.oninput = render;
  dialog.querySelector('button').onclick = () => dialog.close();
  dialog.onclick = event => { if (event.target === dialog) dialog.close(); };
  dialog.onclose = () => { if (!dialog.open) { commands = []; matches = []; list.replaceChildren(); } };
  trigger.addEventListener('click', open);
  window.addEventListener('keydown', key, true);
  return () => {
    trigger.removeEventListener('click', open);
    window.removeEventListener('keydown', key, true);
    dialog.remove();
  };
}

// A trackpad can scroll a long ribbon directly. Provide the same access with
// a mouse wheel and show which direction still has tools off screen.
export function setupRibbon(scroll) {
  const controls = scroll.parentElement.querySelector('.ribbon-navigation');
  const [back, next] = controls.querySelectorAll('button');
  function refresh() {
    if (!scroll.clientWidth) return;
    const remaining = scroll.scrollWidth - scroll.clientWidth;
    controls.hidden = remaining <= (controls.hidden ? 1 : controls.offsetWidth + 1);
    back.disabled = scroll.scrollLeft <= 1;
    next.disabled = scroll.scrollLeft >= remaining - 1;
  }
  function step(direction) {
    const width = Math.max(100, scroll.clientWidth * .78);
    scroll.scrollBy({left: direction * width, behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'instant' : 'smooth'});
  }
  function wheel(e) {
    if (controls.hidden || e.ctrlKey || e.shiftKey || Math.abs(e.deltaX) >= Math.abs(e.deltaY) ||
        e.target.closest('input, select, textarea')) return;
    e.preventDefault();
    scroll.scrollLeft += e.deltaY * (e.deltaMode === 1 ? 18 : e.deltaMode === 2 ? scroll.clientWidth : 1);
  }
  back.onclick = () => step(-1);
  next.onclick = () => step(1);
  const observer = new ResizeObserver(refresh);
  const observe = () => {
    observer.disconnect();
    observer.observe(scroll);
    for (const group of scroll.children) observer.observe(group);
  };
  observe();
  const mutations = new MutationObserver(observe);
  mutations.observe(scroll,{childList:true});
  scroll.addEventListener('scroll', refresh);
  scroll.addEventListener('wheel', wheel, {passive:false});
  return () => {
    observer.disconnect();
    mutations.disconnect();
    scroll.removeEventListener('scroll', refresh);
    scroll.removeEventListener('wheel', wheel);
  };
}
