const statusText = document.querySelector('#status');
async function start() {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xe8edeb);
  const camera = new THREE.PerspectiveCamera(32, 1, 0.01, 50);
  camera.up.set(0, 0, 1);
  const renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 0.85;
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.domElement.setAttribute('aria-label', 'rTT02 躯干与 RX75S 左右臂三维装配');
  const viewport = document.querySelector("main");
  viewport.appendChild(renderer.domElement);
  const controls = new THREE.TrackballControls(camera, renderer.domElement);
  controls.staticMoving = true;
  controls.minDistance = 0.35;
  controls.maxDistance = 8;
  const draw = () => renderer.render(scene, camera);
  controls.addEventListener('change', draw);
  scene.add(new THREE.HemisphereLight(0xffffff, 0xb3bdbb, 1.05));
  const key = new THREE.DirectionalLight(0xffffff, 1.2);
  key.position.set(2, 4, 4);
  scene.add(key);
  const grid = new THREE.GridHelper(6, 60, 0x9caea8, 0xcbd5d1);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -0.004;
  scene.add(grid);
  const center = new THREE.Vector3(0, 0, 0.8);
  let height = 1.7;
  const views = {perspective: [0.42,1,0.17], front: [0,1,0], side: [1,0,0]};
  function setView(name) {
    controls.target.copy(center);
    camera.up.set(0, 0, 1);
    const distance = height * 2.3 * Math.max(1, 0.72 / camera.aspect);
    camera.position.fromArray(views[name]).normalize().multiplyScalar(distance).add(center);
    camera.lookAt(center);
    controls.update();
    draw();
  }
  function resize() {
    camera.aspect = viewport.clientWidth / viewport.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(viewport.clientWidth, viewport.clientHeight);
    controls.handleResize();
    draw();
  }
  resize();
  window.addEventListener('resize', resize);
  const [gltf, specs] = await Promise.all([
    new THREE.GLTFLoader().loadAsync('robot.glb'),
    fetch('joints.json').then(r => { if (!r.ok) throw Error('关节配置加载失败'); return r.json(); })
  ]);
  const robot = gltf.scene;
  {
    scene.add(robot);
    robot.traverse(part => { if (part.isMesh) { part.material.metalness = 0.15; part.material.roughness = 0.65; } });
    const bounds = new THREE.Box3().setFromObject(robot);
    bounds.getCenter(center);
    height = bounds.max.z - bounds.min.z;
    setView('perspective');
    statusText.hidden = true;
    document.querySelectorAll('button[data-view]').forEach(button =>
      button.onclick = () => setView(button.dataset.view));
    const motion = new RobotMotion(robot, specs);
    const groups = {};
    for (const [group, title] of [['body','躯干'],['l','左臂'],['r','右臂']]) {
      const details = document.createElement('details');
      details.open = group === 'l';
      const summary = document.createElement('summary');
      summary.textContent = title;
      details.append(summary);
      document.querySelector('#joints').append(details);
      groups[group] = details;
    }
    for (const joint of motion.joints) {
      const group = joint.name.includes('_') ? joint.name[0] : 'body';
      const linear = joint.type === 'prismatic';
      joint.factor = linear ? 1000 : 180 / Math.PI;
      joint.unit = linear ? ' mm' : '°';
      const label = document.createElement('label');
      label.textContent = joint.name;
      joint.output = document.createElement('output');
      joint.input = document.createElement('input');
      Object.assign(joint.input, {type:'range', id:joint.name, min:joint.lower*joint.factor,
        max:joint.upper*joint.factor, step:'any', value:0});
      joint.input.setAttribute('aria-label',joint.name);
      joint.input.oninput = () => {
        motion.set(joint, Number(joint.input.value)/joint.factor);
        refresh();
      };
      label.append(joint.output,joint.input);
      groups[group].append(label);
    }
    const handles = ['l','r'].map((side,i) => {
      const dot = new THREE.Mesh(new THREE.SphereGeometry(0.022,24,16),
        new THREE.MeshBasicMaterial({color:[0x087c77,0xca6630][i],depthTest:false}));
      dot.renderOrder = 2;
      dot.userData.side = side;
      scene.add(dot);
      return dot;
    });
    function refresh(message = '') {
      for (const j of motion.joints) {
        j.input.value = j.value*j.factor;
        j.output.value = (j.value*j.factor).toFixed(1) + j.unit;
      }
      const rows = ['基座坐标系 · XYZ (mm)'];
      for (const dot of handles) {
        dot.position.copy(motion.tip(dot.userData.side));
        rows.push((dot.userData.side === 'l' ? '左  ' : '右  ') +
          dot.position.toArray().map(v => (1000*v).toFixed(1).padStart(7)).join(' '));
      }
      document.querySelector('#coords').textContent = rows.join('\n');
      document.querySelector('#feedback').textContent = message;
      draw();
    }
    document.querySelector('#reset').onclick = () => {
      motion.joints.forEach(j => motion.set(j,0));
      refresh();
    };
    const canvas = renderer.domElement, ray = new THREE.Raycaster(), plane = new THREE.Plane();
    const pointer = new THREE.Vector2(), hit = new THREE.Vector3(), offset = new THREE.Vector3();
    let drag = null;
    function pointRay(e) {
      const rect = canvas.getBoundingClientRect();
      pointer.set(2*(e.clientX-rect.left)/rect.width-1,1-2*(e.clientY-rect.top)/rect.height);
      ray.setFromCamera(pointer,camera);
    }
    canvas.addEventListener('pointerdown', e => {
      if (drag || e.button !== 0) return;
      pointRay(e);
      const picked = ray.intersectObjects(handles,false)[0];
      if (!picked) return;
      e.stopImmediatePropagation();
      e.preventDefault();
      const dot = picked.object;
      plane.setFromNormalAndCoplanarPoint(camera.getWorldDirection(new THREE.Vector3()), dot.position);
      ray.ray.intersectPlane(plane,hit);
      offset.copy(dot.position).sub(hit);
      drag = {id:e.pointerId,side:dot.userData.side};
      controls.enabled = false;
      canvas.setPointerCapture(e.pointerId);
    },true);
    canvas.addEventListener('pointermove', e => {
      pointRay(e);
      if (!drag) {
        canvas.style.cursor = ray.intersectObjects(handles,false).length ? 'grab' : '';
        return;
      }
      if (e.pointerId !== drag.id || !ray.ray.intersectPlane(plane,hit)) return;
      const error = motion.solve(drag.side,hit.add(offset));
      refresh(error > 0.001 ? '目标与末端相距 ' + (error*1000).toFixed(1) + ' mm' : '');
    });
    function release(e) {
      if (drag && drag.id === e.pointerId) { drag = null; controls.enabled = true; }
    }
    for (const event of ['pointerup','pointercancel','lostpointercapture']) canvas.addEventListener(event,release);
    refresh();
    renderer.setAnimationLoop(() => controls.update());
  }
}
start().catch(error => {
  statusText.hidden = false;
  statusText.textContent = '三维预览加载失败：' + error.message;
});
