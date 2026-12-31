// Static technical illustration for browsers without a WebGL context.
export function fallbackGraphic(host) {
  const bolts = Array.from({ length:12 }, (_,i) => `
    <g transform="rotate(${i*30})">
      <rect x="-13" y="-73" width="26" height="18" rx="8" fill="url(#tire)" stroke="#090a0d" transform="skewX(-6)"/>
      <circle cy="-31" r="3" fill="#bec4cb"/>
    </g>`).join('')
  const fins = Array.from({ length:14 }, (_,i) =>
    `<path d="M${304+i*10} ${153-i*2}l80 40v41" fill="none" stroke="#939ba5" stroke-width="3"/>`).join('')
  host.innerHTML = `<svg viewBox="0 0 800 540" role="img" aria-label="小车静态概念图">
    <defs>
      <linearGradient id="metal"><stop stop-color="#565f6b"/><stop offset=".32" stop-color="#a1a9b3"/><stop offset=".62" stop-color="#363d47"/><stop offset="1" stop-color="#171b23"/></linearGradient>
      <linearGradient id="tire" x2="0" y2="1"><stop stop-color="#51565c"/><stop offset=".48" stop-color="#242931"/><stop offset="1" stop-color="#090a0c"/></linearGradient>
      <radialGradient id="optics" cx=".32" cy=".24"><stop stop-color="#94a8dd"/><stop offset=".32" stop-color="#272e4d"/><stop offset=".7" stop-color="#070911"/><stop offset="1" stop-color="#343c58"/></radialGradient>
      <g id="wheel" transform="skewY(-14) scale(.83 1)">
        <circle cx="-36" cy="-19" r="70" fill="url(#tire)"/>
        <circle r="68" fill="#11151b" stroke-width="5" stroke="#3e444f"/>
        <circle r="46" stroke="var(--accent)" stroke-width="4" fill="#262931"/>
        ${bolts}<circle r="21" fill="url(#metal)"/><circle r="11" fill="#1d2127"/>
      </g>
    </defs>
    <ellipse cx="404" cy="395" rx="334" ry="103" fill="var(--surface2)" stroke="var(--line2)"/>
    <ellipse cx="406" cy="386" rx="256" ry="76" opacity=".48"/>
    <g data-part="chassis">
      <use href="#wheel" x="211" y="332"/><use href="#wheel" x="433" y="262"/>
      <path d="M189 269 476 187 610 266 610 333 350 411 189 333Z" fill="url(#tire)" stroke="#717781"/>
      <path d="M201 306 350 380 602 302" stroke="var(--accent)" stroke-width="7" fill="none"/>
      <use href="#wheel" x="589" y="328"/><use href="#wheel" x="381" y="395"/>
      <path d="M145 252 462 168 658 251V268L343 360 145 270Z" fill="url(#metal)" stroke="#262931"/>
      <path d="M145 252 462 161 658 251 343 342Z" fill="#333944" stroke="#9ca5ac" stroke-width="3"/>
    </g>
    <g data-part="lidar" transform="translate(510 85)">
      <path d="M-39 65v66M39 65v66" stroke="#8b929d" stroke-width="11"/>
      <path d="M-65 2V78Q0 113 65 78V2Z" fill="url(#metal)"/>
      <ellipse rx="65" ry="25" fill="#424855" stroke="#959ca5"/>
      <path d="M-65 30Q0 65 65 30V66Q0 100-65 66Z" fill="#0b0c13" opacity=".9"/>
      <path d="M-65 16Q0 57 65 16" stroke="var(--accent)" stroke-width="5" fill="none"/>
    </g>
    <g data-part="compute">
      <path d="M293 167 438 119 533 169V221L384 262 293 212Z" fill="#161a21"/>
      ${fins}<ellipse cx="402" cy="164" rx="47" ry="24" fill="url(#tire)" stroke="#777d85" stroke-width="5"/>
      <ellipse cx="402" cy="164" rx="17" ry="10" fill="url(#metal)"/>
    </g>
    <g data-part="camera" transform="translate(170 157) skewY(24)">
      <path d="M16 44v45h144V44" stroke="#8d96a1" stroke-width="11" fill="none"/>
      <rect x="12" y="-14" width="190" height="72" rx="17" fill="url(#metal)"/>
      <rect width="187" height="68" rx="15" fill="#161a21" stroke="#68717d" stroke-width="4"/>
      <g fill="url(#optics)" stroke="#697482" stroke-width="4">
        <circle cx="31" cy="34" r="16"/><circle cx="93" cy="34" r="25" stroke="var(--accent)" stroke-width="6"/><circle cx="155" cy="34" r="16"/>
      </g>
    </g>
  </svg>`
  return { camera:[263,233], compute:[402,164], lidar:[510,82], chassis:[381,395] }
}
