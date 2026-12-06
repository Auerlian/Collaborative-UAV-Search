/* Interactive cutaway of a saved generated Gazebo world. */
(function (root) {
  const palette = {
    floor: [.52, .57, .64], wall: [.79, .83, .89],
    prop: [.63, .50, .37], target: [1, .38, .32], spawn: [.37, .67, 1],
  };
  const corners = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
    [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]];
  // Counterclockwise when viewed from outside the box.
  const faces = [[[4, 5, 6, 7], 1], [[0, 3, 2, 1], .55], [[0, 1, 5, 4], .72],
    [[1, 2, 6, 5], .84], [[2, 3, 7, 6], .72], [[3, 0, 4, 7], .84]];
  const clamp = (value, low, high) => Math.min(high, Math.max(low, value));

  function transform([x, y, z], [tx, ty, tz, roll = 0, pitch = 0, yaw = 0]) {
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    [y, z] = [cr * y - sr * z, sr * y + cr * z];
    [x, z] = [cp * x + sp * z, -sp * x + cp * z];
    return [tx + cy * x - sy * y, ty + sy * x + cy * y, tz + z];
  }

  function canvas(layout, camera, onOrbit) {
    const element = document.createElement('canvas');
    element.className = 'world-3d';
    element.tabIndex = 0;
    element.setAttribute('role', 'img');
    element.setAttribute('aria-label', `Interactive 3D cutaway of ${layout.file}. Arrow keys orbit. Plus and minus zoom.`);
    const ctx = element.getContext('2d');
    const [left, bottom, right, top] = layout.bounds;
    const centerX = (left + right) / 2, centerY = (bottom + top) / 2;
    const span = Math.hypot(right - left, top - bottom);
    const models = [...layout.geometry, ...layout.spawns.map(({x, y}) => ({
      pose: [x, y, .12], local: [0, 0, 0], size: [.30, .30, .24], kind: 'spawn',
    }))].map(({pose, local, size, colour, kind}) => ({
      kind, colour: colour || palette[kind],
      vertices: corners.map((corner) => transform(transform(corner.map((sign, i) => sign * size[i] / 2), local), pose)),
    }));

    function draw() {
      const ratio = Math.min(window.devicePixelRatio || 1, 2);
      const width = Math.round(element.clientWidth * ratio), height = Math.round(element.clientHeight * ratio);
      if (!width || !height) return;
      if (element.width !== width || element.height !== height) {
        element.width = width;
        element.height = height;
      }
      ctx.clearRect(0, 0, width, height);
      const scale = Math.min(width, height) * .87 * camera.zoom / span;
      const cy = Math.cos(camera.yaw), sy = Math.sin(camera.yaw);
      const cp = Math.cos(camera.pitch), sp = Math.sin(camera.pitch);
      const project = ([worldX, worldY, z]) => {
        const x = worldX - centerX, y = worldY - centerY;
        const north = sy * x + cy * y;
        return [width / 2 + scale * (cy * x - sy * y),
          height / 2 - scale * (north * sp + (z - .7) * cp),
          (z - .7) * sp - north * cp];
      };
      const surfaces = [];
      for (const {kind, colour, vertices} of models) {
        const points = vertices.map(project);
        for (const [indices, shade] of faces) {
          const polygon = indices.map((index) => points[index]);
          const [a, b, c] = polygon;
          if ((b[0] - a[0]) * (c[1] - a[1]) >= (b[1] - a[1]) * (c[0] - a[0])) continue;
          const depth = polygon.reduce((sum, point) => sum + point[2], 0) / 4;
          const fill = colour.map((channel) => Math.round(255 * channel * shade)).join(',');
          surfaces.push({polygon, depth, floor: kind === 'floor', fill});
        }
      }
      surfaces.sort((a, b) => Number(b.floor) - Number(a.floor) || a.depth - b.depth);
      ctx.lineWidth = ratio * .55;
      ctx.strokeStyle = 'rgba(13, 20, 34, .22)';
      for (const {polygon, fill} of surfaces) {
        ctx.beginPath();
        polygon.forEach(([x, y], i) => i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y));
        ctx.closePath();
        ctx.fillStyle = `rgb(${fill})`;
        ctx.fill();
        ctx.stroke();
      }
    }

    function orbit(dx, dy) {
      camera.yaw += dx;
      camera.pitch = clamp(camera.pitch + dy, .22, 1.52);
      draw();
    }
    function zoom(factor) {
      camera.zoom = clamp(camera.zoom * factor, .6, 4);
      draw();
    }
    let pointer = null;
    element.addEventListener('pointerdown', (event) => {
      if (pointer || event.button !== 0) return;
      pointer = event;
      element.setPointerCapture(event.pointerId);
      onOrbit(true);
    });
    element.addEventListener('pointermove', (event) => {
      if (!pointer || pointer.pointerId !== event.pointerId) return;
      orbit((event.clientX - pointer.clientX) * .012, (event.clientY - pointer.clientY) * .012);
      pointer = event;
    });
    element.addEventListener('lostpointercapture', () => { pointer = null; onOrbit(false); });
    element.addEventListener('keydown', (event) => {
      switch (event.key) {
        case 'ArrowLeft': orbit(-.12, 0); break;
        case 'ArrowRight': orbit(.12, 0); break;
        case 'ArrowUp': orbit(0, .10); break;
        case 'ArrowDown': orbit(0, -.10); break;
        case '+': case '=': zoom(1.15); break;
        case '-': zoom(1 / 1.15); break;
        default: return;
      }
      event.preventDefault();
    });
    element.addEventListener('wheel', (event) => {
      if (document.activeElement !== element) return;
      event.preventDefault();
      zoom(event.deltaY < 0 ? 1.1 : 1 / 1.1);
    }, {passive: false});
    requestAnimationFrame(draw);
    return element;
  }

  root.MCWorldScene = {canvas};
})(window);
