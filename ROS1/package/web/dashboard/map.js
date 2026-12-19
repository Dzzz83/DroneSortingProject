const NS = 'http://www.w3.org/2000/svg';

function element(name, attributes = {}, content = '') {
  const node = document.createElementNS(NS, name);
  for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, value);
  node.textContent = content;
  return node;
}

export class CourseMap {
  constructor(svg, course) {
    this.svg = svg;
    this.course = course;
    this.follow = false;
    this.state = null;
    this.annotations = [];
    this.background = document.getElementById('map-background');
    this.labels = document.getElementById('map-labels');
    this.trail = document.getElementById('map-trail');
    this.drone = document.getElementById('map-drone');
    this.destination = document.getElementById('map-destination');
    this.destinationRing = element('circle', {r: 17, class: 'destination-ring'});
    this.destination.append(this.destinationRing);
    this.drawCourse();
    this.bindControls();
    new ResizeObserver(() => this.applyView()).observe(svg);
    this.fit(course.fit_bounds);
    document.fonts.ready.then(() => this.applyView());
  }

  drawCourse() {
    const [x1, y1, x2, y2] = this.course.bounds;
    this.background.append(element('rect', {
      x: x1, y: -y2, width: x2 - x1, height: y2 - y1, fill: 'url(#grid)',
    }));
    for (const shape of this.course.shapes) {
      const polygon = element('polygon', {
        points: shape.points.map(point => `${point.x},${-point.y}`).join(' '),
        class: shape.kind,
      });
      polygon.append(element('title', {}, `${shape.label} · ${shape.z_min.toFixed(1)}–${shape.z_max.toFixed(1)} m · ${shape.approximation}`));
      this.background.append(polygon);
    }
    for (const region of this.course.regions) {
      const isPickup = region.label === 'Warehouse A';
      const landmark = this.course.landmarks.find(item => item.kind === (isPickup ? 'pickup' : 'delivery'));
      const x = isPickup ? x1 : x2;
      const y = (landmark?.position.y ?? region.center.y) + (isPickup ? 9 : 5);
      const group = element('g', {class: 'warehouse-callout'});
      group.append(element('path', {class: 'label-leader'}));
      group.append(element('text', {class: 'warehouse-label map-label'}, region.label));
      group.append(element('text', {y: 20, class: 'warehouse-subtitle map-label'}, isPickup ? 'Pickup warehouse' : 'Delivery warehouse'));
      this.labels.append(group);
      this.annotations.push({group, x, y, side: isPickup ? 'left' : 'right'});
    }
    const pickup = this.course.landmarks.find(item => item.kind === 'pickup');
    const delivery = this.course.landmarks.find(item => item.kind === 'delivery');
    if (pickup && delivery) {
      const group = element('g', {class: 'yard-callout'});
      group.append(element('path', {class: 'label-leader'}));
      group.append(element('text', {class: 'warehouse-label map-label'}, 'Loading yard'));
      group.append(element('text', {y: 20, class: 'warehouse-subtitle map-label'}, 'Obstacle course'));
      this.labels.append(group);
      this.annotations.push({group, x: x2, y: (pickup.position.y + delivery.position.y) / 2, side: 'right'});
    }
    for (const landmark of this.course.landmarks) {
      const group = element('g', {class: `landmark-${landmark.kind}`});
      const symbol = landmark.kind === 'pickup'
        ? element('path', {d: 'M0-9 9 0 0 9-9 0Z', class: 'landmark-symbol'})
        : landmark.kind === 'delivery'
          ? element('rect', {x: -7, y: -7, width: 14, height: 14, rx: 2, class: 'landmark-symbol'})
          : element('circle', {r: 4, class: 'landmark-symbol'});
      group.append(symbol);
      const isStart = landmark.kind === 'start';
      const label = landmark.kind === 'delivery' ? 'Dropoff B' : landmark.label;
      group.append(element('text', {
        x: isStart ? -14 : 18, y: 5,
        'text-anchor': isStart ? 'end' : 'start', class: 'landmark-label map-label',
      }, label));
      this.labels.append(group);
      this.annotations.push({group, x: landmark.position.x, y: landmark.position.y});
    }
  }

  bindControls() {
    document.getElementById('fit').onclick = () => {
      this.setFollow(false);
      this.fit(this.course.fit_bounds);
    };
    document.getElementById('whole').onclick = () => {
      this.setFollow(false);
      this.fit(this.course.bounds);
    };
    document.getElementById('zoom-in').onclick = () => this.zoom(.8);
    document.getElementById('zoom-out').onclick = () => this.zoom(1.25);
    document.getElementById('follow').onclick = () => this.setFollow(!this.follow);
    this.svg.addEventListener('wheel', event => {
      event.preventDefault();
      this.zoom(event.deltaY > 0 ? 1.12 : .89);
    }, {passive: false});
    let drag = null;
    this.svg.addEventListener('pointerdown', event => {
      drag = [event.clientX, event.clientY, this.view.slice()];
      this.svg.setPointerCapture(event.pointerId);
      this.setFollow(false);
    });
    this.svg.addEventListener('pointermove', event => {
      if (!drag) return;
      const matrix = this.svg.getScreenCTM();
      if (!matrix?.a) return;
      this.view = [
        drag[2][0] - (event.clientX - drag[0]) / matrix.a,
        drag[2][1] - (event.clientY - drag[1]) / matrix.d,
        ...drag[2].slice(2),
      ];
      this.applyView();
    });
    this.svg.addEventListener('pointerup', () => { drag = null; });
    this.svg.addEventListener('pointercancel', () => { drag = null; });
    this.svg.addEventListener('keydown', event => {
      const directions = {ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1]};
      const direction = directions[event.key];
      if (direction) {
        event.preventDefault();
        this.setFollow(false);
        this.view[0] += direction[0] * this.view[2] * .05;
        this.view[1] += direction[1] * this.view[3] * .05;
        this.applyView();
      } else if (event.key === '+' || event.key === '=') this.zoom(.8);
      else if (event.key === '-') this.zoom(1.25);
      else if (event.key === '0') {
        this.setFollow(false);
        this.fit(this.course.fit_bounds);
      }
    });
  }

  fit([x1, y1, x2, y2]) {
    this.view = [x1, -y2, x2 - x1, y2 - y1];
    this.applyView();
  }

  zoom(factor) {
    const width = this.view[2] * factor;
    if (width < 5 || width > 500) return;
    this.view = [
      this.view[0] + this.view[2] * (1 - factor) / 2,
      this.view[1] + this.view[3] * (1 - factor) / 2,
      width, this.view[3] * factor,
    ];
    this.applyView();
  }

  setFollow(value) {
    this.follow = value;
    document.getElementById('follow').setAttribute('aria-pressed', String(value));
    if (this.state) this.update(this.state);
  }

  applyView() {
    if (!this.view) return;
    this.svg.setAttribute('viewBox', this.view.join(' '));
    const matrix = this.svg.getScreenCTM();
    if (!matrix || matrix.a <= 0) return;
    const rect = this.svg.getBoundingClientRect();
    // Geometry remains in metres; annotation typography and symbols stay in screen pixels.
    for (const annotation of this.annotations) {
      const {group, x, y, side} = annotation;
      group.setAttribute('transform', `translate(${x} ${-y}) scale(${1 / matrix.a})`);
      if (!side) continue;
      const anchorX = matrix.a * x + matrix.e - rect.left;
      const isNarrowWarehouse = rect.width < 600 && group.classList.contains('warehouse-callout');
      const desiredX = isNarrowWarehouse ? 16 : side === 'left' ? anchorX - 198 : anchorX + 28;
      const texts = group.querySelectorAll('text');
      const labelWidth = Math.max(...Array.from(texts, text => text.getComputedTextLength()));
      const labelX = Math.max(16, Math.min(rect.width - labelWidth - 16, desiredX)) - anchorX;
      for (const text of texts) text.setAttribute('x', labelX);
      const lineEnd = side === 'left' ? labelX + labelWidth + 14 : labelX - 10;
      group.querySelector('path').setAttribute('d', `M0 0H${lineEnd}`);
    }
    this.placeDestination(matrix);
    if (this.state?.position) this.placeDrone(matrix);
  }

  placeDrone(matrix = this.svg.getScreenCTM()) {
    if (!matrix || matrix.a <= 0) return;
    const state = this.state;
    this.drone.setAttribute('transform', `translate(${state.position[0]} ${-state.position[1]}) scale(${1 / matrix.a})`);
    const arrow = document.getElementById('travel-arrow');
    arrow.style.display = state.heading_deg === null ? 'none' : '';
    arrow.setAttribute('transform', `rotate(${state.heading_deg || 0})`);
  }

  placeDestination(matrix = this.svg.getScreenCTM()) {
    const destination = this.state?.workflow?.destination;
    this.destination.style.display = destination ? '' : 'none';
    if (destination && matrix?.a > 0) {
      this.destination.setAttribute('transform', `translate(${destination[0]} ${-destination[1]}) scale(${1 / matrix.a})`);
    }
  }

  update(state) {
    this.state = state;
    const matchesLayout = state.layout_id === this.course.layout_id && state.layout_revision === this.course.revision;
    const mismatch = state.position && !matchesLayout;
    this.background.style.display = mismatch ? 'none' : '';
    this.labels.style.display = mismatch ? 'none' : '';
    const warning = document.getElementById('map-warning');
    warning.hidden = !mismatch;
    warning.textContent = 'Layout is unverified or changed. Re-export the course map in Unity; live position remains available.';
    this.svg.classList.toggle('stale', state.stale);
    this.drone.style.display = state.position ? '' : 'none';
    this.drone.removeAttribute('hidden');
    if (state.position) {
      if (this.follow) {
        this.view[0] = state.position[0] - this.view[2] / 2;
        this.view[1] = -state.position[1] - this.view[3] / 2;
        this.applyView();
      }
      this.placeDrone();
    }
    while (this.trail.children.length > state.trail.length) this.trail.lastChild.remove();
    state.trail.forEach((points, index) => {
      let segment = this.trail.children[index];
      if (!segment) {
        segment = element('g');
        segment.append(element('polyline', {class: 'trail-line trail-underlay'}));
        segment.append(element('polyline', {class: 'trail-line'}));
        this.trail.append(segment);
      }
      const coordinates = points.map(point => `${point[0]},${-point[1]}`).join(' ');
      for (const line of segment.children) {
        if (line.getAttribute('points') !== coordinates) line.setAttribute('points', coordinates);
      }
    });
    this.placeDestination();
  }
}
