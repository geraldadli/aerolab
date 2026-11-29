const link = document.querySelector('.coach-jump');

if (link) {
  const panel = document.getElementById(link.hash.slice(1));

  function revealCoach() {
    if (location.hash !== link.hash) return;
    if (panel.id === 'wing-coach' && document.querySelector('#view-lab').hidden) {
      document.querySelector('[data-view="lab"]').click();
    }
    if (panel instanceof HTMLDetailsElement) panel.open = true;
    requestAnimationFrame(() => {
      panel.scrollIntoView({ block: 'start' });
      panel.focus({ preventScroll: true });
    });
  }

  link.addEventListener('click', revealCoach);
  window.addEventListener('hashchange', revealCoach);
  revealCoach();
}
