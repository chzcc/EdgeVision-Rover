const shapes = {
  sun: '<circle cx="12" cy="12" r="4"/><path d="M12 2v2m0 16v2M2 12h2m16 0h2M5 5l1.5 1.5m11 11L19 19M5 19l1.5-1.5m11-11L19 5"/>',
  moon: '<path d="M20.8 14A9 9 0 0 1 10 3.2 9 9 0 1 0 20.8 14Z"/>',
  arrow: '<path d="M3 12h17m-6-6 6 6-6 6"/>',
  play: '<path d="m7 4 13 8-13 8Z"/>',
  pause: '<path stroke-width="4" d="M8 5v14m8-14v14"/>',
  drag: '<rect x="6" y="2" width="12" height="20" rx="6"/><path d="M12 6v4"/>',
  expand: '<path d="M4 9V4h5m6 0h5v5M4 15v5h5m6 0h5v-5"/>',
  shrink: '<path d="M4 9h5V4m6 0v5h5M4 15h5v5m6 0v-5h5"/>',
  labels: '<path d="M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12Z"/><circle cx="12" cy="12" r="3"/>',
  explode: '<path d="m2 7 10-5 10 5-10 5ZM2 12l10 5 10-5M2 17l10 5 10-5"/>',
  spin: '<path d="M9 6c-4 .7-7 3-7 6 0 4 5 6 10 6s10-2 10-6c0-3-3-5-6-6m3-3-4 3 3 4"/>',
  plus: '<circle cx="10.5" cy="10.5" r="7"/><path d="m16 16 5 5M7.5 10.5h6m-3-3v6"/>',
  minus: '<circle cx="10.5" cy="10.5" r="7"/><path d="m16 16 5 5M7.5 10.5h6"/>',
  reset: '<path d="M4 10a8.3 8.3 0 1 1 1 7M4 4v6h6"/>',
  close: '<path d="m6 6 12 12M6 18 18 6"/>',
  camera: '<rect x="2" y="6" width="20" height="12" rx="3"/><circle cx="12" cy="12" r="3"/><path d="M5 12h.5m13 0h.5"/>',
  lidar: '<ellipse cx="12" cy="7" rx="9" ry="4"/><path d="M3 7v10a9 4 0 0 0 18 0V7M3 12a9 4 0 0 0 18 0"/>',
  compute: '<rect x="5" y="5" width="14" height="14" rx="2"/><path d="M9 9h6v6H9zM9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3"/>',
  chassis: '<path d="M2 8h20v8H2zM4 8V5h4v3m8 0V5h4v3M4 16v3h4v-3m8 0v3h4v-3"/>',
}

export function icon(name) {
  return `<svg aria-hidden="true" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linejoin="round" stroke-linecap="round">${shapes[name]}</svg>`
}

export function iconButton(button, name, title) {
  button.title = title
  button.setAttribute('aria-label', title)
  button.innerHTML = icon(name)
}
