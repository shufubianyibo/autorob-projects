// Optional adapter for the UNFINISHED official stencil, loaded after home.html's script.
// Schematic pose viewer only; does not change the Project 3 runtime or simulate contact.
my_init = function () {
    textbar=document.createElement('div');
    textbar.style.cssText='position:absolute;top:12px;left:12px;color:#fff;background:#182532;padding:10px;font:14px monospace;z-index:5';
    textbar.innerHTML='<div id=cleaner-pose-label></div>';
    ['Retracted','Lifted','Lifted + forward slide'].forEach(function(label,index) {
        var button=document.createElement('button'); button.textContent=label;
        button.onclick=function(){cleanerPreviewPose(index);}; textbar.appendChild(button);
    });
    document.body.appendChild(textbar);
    kineval.params.just_starting=false;
    ['display_joints','display_joints_active','display_joints_axes','display_joints_active_axes','display_links_axes','display_base_axes','display_collision_bboxes'].forEach(function(k){kineval.params[k]=false;});
    camera.position.set(0.36,0.23,0.38);
    camera.lookAt(new THREE.Vector3(0,0.03,0));
    // Official stencil registers the renderer object as a callback; remove it.
    camera_controls.removeEventListener('change',renderer);
    camera_controls.target.set(0,0.03,0); camera_controls.update();
    camera.near=0.001; camera.updateProjectionMatrix();
    // Translucent chassis reveals the tucked-under mechanisms; export itself stays opaque.
    robot.links.chassis_link.geom.material.transparent=true;
    robot.links.chassis_link.geom.material.opacity=0.35;
    cleanerPreviewPose(0);
};
my_animate = function () { kineval.robotDraw(); };

function cleanerPreviewPose(mode) {
    var lift=mode>0?0.05:0, slide=mode>1?0.08:0;
    Object.keys(robot.joints).forEach(function(name){robot.joints[name].angle=0;});
    ['left','right'].forEach(function(side){
        robot.joints[side+'_lift_joint'].angle=lift;
        robot.joints[side+'_slide_joint'].angle=slide;
    });
    // Prescribed chassis elevation makes the deployed feet visible above the floor.
    // It is a display pose, not a computed ground-contact response.
    var base=new THREE.Matrix4().makeTranslation(0,lift,0);
    base.multiply(new THREE.Matrix4().makeRotationX(-Math.PI/2));
    function rows(m) {var a=m.elements; return [[a[0],a[4],a[8],a[12]],[a[1],a[5],a[9],a[13]],[a[2],a[6],a[10],a[14]],[a[3],a[7],a[11],a[15]]];}
    function visit(link,world) {
        robot.links[link].xform=rows(world);
        robot.links[link].children.forEach(function(name){
            var j=robot.joints[name], o=j.origin;
            var q=new THREE.Quaternion().setFromEuler(new THREE.Euler(o.rpy[0],o.rpy[1],o.rpy[2],'ZYX'));
            var local=new THREE.Matrix4().compose(new THREE.Vector3(o.xyz[0],o.xyz[1],o.xyz[2]),q,new THREE.Vector3(1,1,1));
            if(j.type==='prismatic') local.multiply(new THREE.Matrix4().makeTranslation(j.axis[0]*j.angle,j.axis[1]*j.angle,j.axis[2]*j.angle));
            var child=new THREE.Matrix4().multiplyMatrices(world,local);
            j.xform=rows(child); visit(j.child,child);
        });
    }
    visit(robot.base,base);
    document.getElementById('cleaner-pose-label').textContent=
        ['Retracted','Lifted: 5 cm','Lifted + forward slide: 5 cm / 8 cm'][mode]+' | schematic, no contact physics';
}
