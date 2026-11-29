function revealCoach() {
  const id = location.hash.slice(1);
  if (!['wing-coach', 'airfoil-coach', 'design-coach'].includes(id)) return;
  const panel = document.getElementById(id);
  if (!panel) return;
  if (id === 'wing-coach' && document.querySelector('#view-lab').hidden) {
    document.querySelector('[data-view="lab"]').click();
  }
  if (panel instanceof HTMLDetailsElement) panel.open = true;
  requestAnimationFrame(() => {
    panel.scrollIntoView({ block: 'start' });
    panel.focus({ preventScroll: true });
  });
}

window.addEventListener('hashchange', revealCoach);
revealCoach();
