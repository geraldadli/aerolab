const coaches = [
  { id: 'wing-coach', page: './', label: 'Wing Fundamentals', mode: 'Hybrid AI' },
  { id: 'airfoil-coach', page: './airfoils.html', label: 'Airfoil Lab', mode: 'Cloud AI' },
  { id: 'design-coach', page: './flight-design-lab.html', label: 'Design & weather', mode: 'Cloud AI' },
];

const menu = document.createElement('details');
menu.className = 'coach-navigation';
const toggle = document.createElement('summary');
toggle.className = 'tab';
toggle.textContent = 'AI coaches';
const destinations = document.createElement('div');
destinations.className = 'coach-destinations';

function revealCoach() {
  const coach = coaches.find(({ id }) => location.hash === `#${id}`);
  const panel = coach && document.getElementById(coach.id);
  if (!panel) return;
  if (coach.id === 'wing-coach' && document.querySelector('#view-lab').hidden) {
    document.querySelector('[data-view="lab"]').click();
  }
  if (panel instanceof HTMLDetailsElement) panel.open = true;
  requestAnimationFrame(() => {
    panel.scrollIntoView({ block: 'start' });
    panel.focus({ preventScroll: true });
  });
}

for (const { id, page, label, mode } of coaches) {
  const link = document.createElement('a');
  const currentLab = document.getElementById(id);
  link.href = `${currentLab ? '' : page}#${id}`;
  const description = document.createElement('small');
  description.textContent = currentLab ? `${mode} · This lab` : mode;
  link.append(label, description);
  link.addEventListener('click', () => {
    menu.open = false;
    if (currentLab && location.hash === `#${id}`) revealCoach();
  });
  destinations.append(link);
}
menu.append(toggle, destinations);
document.querySelector('[aria-label="Workspaces"]').append(menu);

document.addEventListener('pointerdown', event => {
  if (!menu.contains(event.target)) menu.open = false;
});
menu.addEventListener('keydown', event => {
  if (event.key === 'Escape' && menu.open) {
    menu.open = false;
    toggle.focus();
  }
});
window.addEventListener('hashchange', revealCoach);
revealCoach();
