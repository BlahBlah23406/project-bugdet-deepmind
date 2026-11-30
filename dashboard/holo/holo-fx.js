/* Holo Lab. The XY plane is the workbench and all distances are millimetres. */
(function (global) {
  'use strict';

  const palette = {
    body: 0x57c4ce, motor: 0x5696ad, metal: 0x93ccd2, plate: 0x70bac7,
    pink: 0xc298ad, cyan: 0x76cdd1, teal: 0x65b7ac, pcb: 0x519c97, belt: 0x497b89
  };

  async function create({ THREE, renderer, scene, camera }) {
    const owned = new Set();
    const surfaces = new Map();
    const edgeCache = new Map();
    const reticles = [];
    const own = resource => { owned.add(resource); return resource; };
    const previousBackground = scene.background;
    scene.background = new THREE.Color(0x0a131b);

    // Edge lines, dimmed and tinted violet below the floor like the surfaces
    function edgeMaterial(color, opacity) {
      return new THREE.ShaderMaterial({
        transparent: true, depthWrite: false,
        uniforms: { color: { value: new THREE.Color(color) }, opacity: { value: opacity } },
        vertexShader: `
          varying float wz;
          void main() {
            wz = (modelMatrix * vec4(position, 1.)).z;
            gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.);
          }`,
        fragmentShader: `
          uniform vec3 color;
          uniform float opacity;
          varying float wz;
          void main() {
            float under = 1. - smoothstep(-4., 0., wz);
            gl_FragColor = vec4(mix(color, vec3(.62, .52, .95), under * .6), opacity * mix(1., .45, under));
            #include <colorspace_fragment>
          }`
      });
    }

    function surface(role, ghost) {
      const key = ghost ? 'ghost' : role;
      if (surfaces.has(key)) return surfaces.get(key);
      const material = ghost
        ? new THREE.MeshBasicMaterial({ color: 0xd9a76d, transparent: true, opacity: 0.024, depthWrite: false })
        : new THREE.ShaderMaterial({
          transparent: true, depthWrite: true, polygonOffset: true, polygonOffsetFactor: 1,
          uniforms: { tint: { value: new THREE.Color(palette[role]) } },
          vertexShader: `
            varying vec3 n, eye;
            varying float wz;
            void main() {
              wz = (modelMatrix * vec4(position, 1.)).z;
              vec4 p = modelViewMatrix * vec4(position, 1.);
              n = normalMatrix * normal;
              eye = -p.xyz;
              gl_Position = projectionMatrix * p;
            }`,
          fragmentShader: `
            uniform vec3 tint;
            varying vec3 n, eye;
            varying float wz;
            void main() {
              vec3 normal = normalize(n);
              float rim = pow(1. - clamp(dot(normal, normalize(eye)), 0., 1.), 3.);
              float light = max(dot(normal, normalize(vec3(-.45,.75,.5))), 0.);
              // Below the floor (z < 0): dimmer and violet, so it reads as under the bench
              float under = 1. - smoothstep(-4., 0., wz);
              vec3 col = mix(tint, vec3(.62, .52, .95), under * .6) * mix(1., .5, under);
              gl_FragColor = vec4(col * (.19 + .45 * light + .42 * rim), (.68 + .19 * rim) * mix(1., .6, under));
              #include <colorspace_fragment>
            }`
        });
      const result = {
        fill: own(material),
        line: own(edgeMaterial(ghost ? 0xedb376 : palette[role], ghost ? 0.26 : 0.73))
      };
      surfaces.set(key, result);
      return result;
    }

    // Calibration rebuilds dispose the source CAD geometries. Release the matching outlines too.
    function releaseEdges(event) {
      const source = event.target;
      edgeCache.get(source).dispose();
      edgeCache.delete(source);
      source.removeEventListener('dispose', releaseEdges);
    }

    function decorate(root, variant) {
      if (!root) return root;
      const ghost = variant === 'ghost';
      root.traverse(mesh => {
        if (!mesh.isMesh) return;
        const source = mesh.geometry;
        if (!edgeCache.has(source)) {
          edgeCache.set(source, new THREE.EdgesGeometry(source, 32));
          source.addEventListener('dispose', releaseEdges);
        }
        const role = mesh.userData.role;
        const mat = surface(Object.hasOwn(palette, role) ? role : 'body', ghost);
        mesh.material = mat.fill;
        mesh.renderOrder = ghost ? 3 : 1;
        let edges = mesh.children.find(child => child.userData.__holoEdge);
        if (!edges) {
          edges = new THREE.LineSegments(edgeCache.get(source), mat.line);
          edges.userData.__holoEdge = true;
          edges.raycast = () => {};
          mesh.add(edges);
        }
        edges.geometry = edgeCache.get(source);
        edges.material = mat.line;
        edges.renderOrder = ghost ? 4 : 2;
      });
      return root;
    }

    const floor = new THREE.Mesh(own(new THREE.PlaneGeometry(3200, 3200)), own(new THREE.ShaderMaterial({
      transparent: true, side: THREE.DoubleSide, depthWrite: false,
      extensions: { derivatives: true },
      vertexShader: `
        varying vec2 xy;
        void main() {
          xy = position.xy;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.);
        }`,
      fragmentShader: `
        varying vec2 xy;
        float grid(float stepMm) {
          vec2 q = xy / stepMm;
          vec2 footprint = max(fwidth(q), vec2(.0001));
          vec2 d = abs(fract(q + .5) - .5) / footprint;
          vec2 ink = (1. - smoothstep(vec2(.1), vec2(1.), d))
                   * (1. - smoothstep(vec2(.22), vec2(.65), footprint));
          return max(ink.x, ink.y);
        }
        void main() {
          float r = length(xy);
          float fade = 1. - smoothstep(350., 1500., r);
          float rings = min(abs(r - 250.), abs(r - 500.)) / max(fwidth(r), .1);
          float lines = .13 * grid(50.) + .19 * grid(250.) + .13 * (1. - smoothstep(.1, 1., rings));
          float pad = .14 * exp(-dot(xy, xy) / 19000.);
          vec3 tint = gl_FrontFacing ? vec3(.27,.53,.57) : vec3(.42,.38,.55);
          gl_FragColor = vec4(tint, fade * (.032 + lines + pad));
        }`
    })));
    floor.renderOrder = -1;
    scene.add(floor);

    function ring(radius, material) {
      const points = Array.from({ length: 96 }, (_, i) => {
        const angle = i * Math.PI / 48;
        return new THREE.Vector3(radius * Math.cos(angle), radius * Math.sin(angle), 0);
      });
      return new THREE.LineLoop(own(new THREE.BufferGeometry().setFromPoints(points)), material);
    }

    function lineMaterial(opacity) {
      return own(new THREE.LineBasicMaterial({ transparent: true, opacity, depthWrite: false }));
    }

    function makeMarker() {
      const object = new THREE.Group();
      object.visible = false;
      const ink = lineMaterial(.95);
      const projection = lineMaterial(.48);
      const dot = own(new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }));
      const head = ring(14, ink);
      head.add(new THREE.Mesh(own(new THREE.CircleGeometry(3.3, 16)), dot));
      const foot = ring(10, projection);
      const segment = own(new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(), new THREE.Vector3(0, 0, 1)
      ]));
      const drop = new THREE.Line(segment, projection);
      object.add(head, foot, drop);
      reticles.push(head);
      function set(point, ok) {
        object.visible = !!point && [point.x, point.y, point.z].every(Number.isFinite);
        if (!object.visible) return;
        object.position.set(point.x, point.y, 0);
        head.position.z = point.z;
        drop.scale.z = point.z;
        const color = ok === false ? 0xff8489 : 0x8de5b3;
        for (const material of [ink, projection, dot]) material.color.setHex(color);
      }
      return { object, set };
    }

    function makePlane() {
      const object = new THREE.Group();
      object.visible = false;
      const fill = own(new THREE.MeshBasicMaterial({
        transparent: true, opacity: .027, side: THREE.DoubleSide, depthWrite: false
      }));
      const outline = lineMaterial(.22);
      object.add(new THREE.Mesh(own(new THREE.CircleGeometry(1, 96)), fill), ring(1, outline));
      function set(heightMm, reachMm, visible) {
        object.visible = !!visible;
        object.position.z = Number.isFinite(heightMm) ? heightMm : 0;
        const radius = Number.isFinite(reachMm) ? Math.max(1, reachMm) : 450;
        object.scale.set(radius, radius, 1);
        const color = heightMm < 0 ? 0xb5a3e2 : 0x8cbac0;
        fill.color.setHex(color);
        outline.color.setHex(color);
      }
      return { object, set };
    }

    function update(dt, t) {
      for (const head of reticles) head.quaternion.copy(camera.quaternion);
    }
    function resize(w, h) {
      renderer.setPixelRatio(Math.min(global.devicePixelRatio || 1, 1.5));
      renderer.setSize(w, h);
      if (camera.isPerspectiveCamera) {
        camera.aspect = w / Math.max(1, h);
        camera.updateProjectionMatrix();
      }
    }
    function dispose() {
      scene.remove(floor);
      scene.background = previousBackground;
      for (const source of edgeCache.keys()) releaseEdges({ target: source });
      for (const resource of owned) resource.dispose();
      owned.clear();
      surfaces.clear();
      reticles.length = 0;
    }
    return { decorate, makeMarker, makePlane, update, render: () => renderer.render(scene, camera), resize, dispose };
  }

  global.HoloFX = { create };
})(window);
