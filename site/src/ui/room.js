// Shared isometric room. All route coordinates are floor positions in the same viewBox.
export const floor = 'M360 79 664 231 360 383 56 231Z'
const grid = Array.from({length:15}, (_,i) => {
  const n = (i+1)*19
  return `M${360-n} ${79+n/2}l304 152M${360+n} ${79+n/2}l-304 152`
}).join('')

export const ground = `<path d="${floor}" transform="translate(0 9)" fill="var(--side)" stroke="var(--rule)"/>
  <path d="${floor}" fill="var(--floor)" stroke="var(--rule)"/>
  <path d="${grid}" fill="none" stroke="var(--rule)" stroke-width=".65" opacity=".53"/>`
export const walls = `<g stroke="var(--rule)" stroke-linejoin="round">
  <path fill="var(--wall)" d="M56 231v-66L360 13v66Z"/>
  <path fill="var(--side)" d="M360 13 664 165v66L360 79Z"/>
  <path d="M56 165 360 13 664 165M56 222 360 70 664 222" fill="none" stroke-width="2"/>
  <path d="M111 195v-42l85-42v42Z" fill="var(--floor)"/>
  <path d="M153 132v42m-42 0 85-42"/>
  <path fill="var(--wall)" d="M539 121v-11l42 21v33l-42-21Z"/>
</g>`

export function bag(x,y,color = '#e95139') {
  return `<g transform="translate(${x} ${y})" fill="${color}">
    <ellipse rx="24" ry="8" opacity=".22" fill="black"/>
    <path d="M-7-36q0-19 14 0" fill="none" stroke="${color}" stroke-width="4"/>
    <path d="M-19-6l3-24q4-14 19-11 14 2 15 18l2 19q-16 12-39-2Z"/>
    <path d="M2-40Q-11-36-10-24l-2 21-7-4 3-24q3-11 18-9" fill="#181724" opacity=".33"/>
    <path d="M-5-20q8-4 21 0l1 13q-12 5-23 1Z" stroke="#401a18" stroke-opacity=".4" stroke-width="1.5"/>
    <path d="M-4-17h18M1-31h6" stroke="white" stroke-width="2" opacity=".66"/>
  </g>`
}

export const chair = `<g transform="translate(460 211)" stroke-linejoin="round">
  <ellipse rx="48" ry="18" fill="black" opacity=".17"/>
  <path d="M-34-53v44m34-28V6m34-58v43M0-66v44" stroke="var(--leg)" stroke-width="6"/>
  <path d="M-40-56 0-76 40-56V-45L0-25-40-45Z" fill="#826348"/>
  <path d="M-40-56 0-76 40-56 0-36Z" fill="#e1bd8d"/>
  <path d="M-2-74v-52l44 22v51Z" fill="#b88c5e" stroke="#ebc391" stroke-width="3"/>
  <path d="M3-113l34 17m-34-7 34 17" stroke="#936a48" stroke-width="3"/>
</g>`

export const furniture = `<g stroke-linejoin="round">
  <g transform="translate(309 137)">
    <path d="M-74-41v39L-23 22 72-25v-40Z" fill="var(--side)" stroke="var(--rule)"/>
    <path d="M-23 22v-39l95-48v40Z" fill="var(--wall)" stroke="var(--rule)"/>
    <path d="M-74-41 20-89 72-65-23-17Z" fill="#c39b73"/>
    <path d="M9-33V5M41-49v38" stroke="var(--rule)"/>
    <path d="M-11-14l7-4m26-12 7-4m25-12 7-4" stroke="var(--leg)" stroke-width="3"/>
    <path d="M-30-47l28-14 19 9-28 14Z" fill="#72503a" stroke="#eee0c9" stroke-width="3"/>
  </g>
  <g transform="translate(594 228)">
    <ellipse cy="2" rx="25" ry="10" opacity=".22"/>
    <path d="M-21-36h42L15 0Q0 8-15 0Z" fill="#999283"/>
    <ellipse cy="-36" rx="21" ry="8" fill="#443933"/>
    <path d="M0-34Q-47-40-36-81-8-76 0-34M0-34Q-24-98 9-109 24-81 0-34M0-34Q5-75 40-77 39-46 0-34" fill="#62806b"/>
    <path d="M0-34Q-8-79-27-91-25-45 0-34M0-34Q29-65 23-86 3-79 0-34" fill="#96ab80"/>
  </g>
</g>`

export function rover(x,y) {
  return `<g transform="translate(${x} ${y})">
    <ellipse rx="38" ry="17" fill="black" opacity=".28"/>
    <path d="M-31-22 5-39 33-25V-9L-3 9-31-5Z" fill="#17191f" stroke="#76808b" stroke-width="2"/>
    <path d="M-31-22 5-39 33-25-3-7Z" fill="#697282" stroke="#a6afba"/>
    <path d="M-27-12-6-2m11-3 24-12" stroke="var(--accent)" stroke-width="3"/>
    <rect x="-15" y="-36" width="23" height="13" rx="5" fill="#15171c"/>
    <ellipse cx="-4" cy="-35" rx="11" ry="5" fill="#9299a4"/>
    <path d="M1-31l17 8" stroke="#1f2026" stroke-width="9"/>
    <circle cx="12" cy="-26" r="4" fill="var(--accent)"/>
  </g>`
}

export const halo = (x,y) => `<ellipse class="halo" cx="${x}" cy="${y}" rx="34" ry="16"/>`
export const route = d => `<path class="route" d="${d}"/>`
export const caption = (x,y,text,className = 'caption') => `<text class="${className}" x="${x}" y="${y}">${text}</text>`
export const art = (name,body) => `<svg viewBox="0 0 720 430" role="img" aria-label="${name}">${body}</svg>`
export const frame = (x,y) => `<path class="capture" transform="translate(${x} ${y})"
  d="M-33-42v-16h15m36 0h15v16M-33-4v16h15m36 0h15V-4"/>`
