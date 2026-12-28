"""Buoy regression. Run from the folder containing Buoy.blend. No saved scene edits."""
import bpy as b
import json, math
from pathlib import Path
from mathutils import Vector as V, Quaternion
out=Path.cwd()/'pass.json'
if out.exists():out.unlink()
b.ops.wm.open_mainfile(filepath=str(Path.cwd()/'Buoy.blend'),load_ui=False,use_scripts=False)
s=b.context.scene
r=b.data.objects['Buoy']
pb=r.pose.bones
O=b.data.objects
eps=.0001
def require(ok,why):
    if not ok: raise RuntimeError(why)
def update():
    b.context.view_layer.update()
    return b.context.evaluated_depsgraph_get()
def point(obj,dg):
    ob=obj.evaluated_get(dg)
    vs=ob.data.vertices
    return V([math.fsum((ob.matrix_world@v.co)[k] for v in vs)/len(vs) for k in range(3)])
def coord(v):return [round(float(i),8) for i in v]
def error(u,v,msg):
    d=(u-v).length
    require(d<eps,msg+' drift '+str(d))
    return d
def check_skin(o,name):
    mods=[m for m in o.modifiers if m.type=='ARMATURE']
    require(len(mods)==1 and mods[0].object==r and mods[0].show_viewport and mods[0].show_render,o.name+' modifier')
    require(name in pb and pb[name].bone.use_deform,o.name+' deform')
    g=o.vertex_groups[name]
    require(all(abs(g.weight(v.index)-1)<1e-6 for v in o.data.vertices),o.name+' weights')
require(not b.data.libraries and not b.utils.blend_paths(absolute=True),'external references')
require(not b.data.actions and not b.data.node_groups and len(pb)==15,'rig structure')
for control in ('Hand.L','Hand.R','Head','Root'):require(pb[control].custom_shape is not None,'missing handle '+control)
require(s.render.engine=='CYCLES' and s.cycles.device=='CPU','render setup')
meshes=[o for o in s.objects if o.type=='MESH' and o.name!='Studio floor']
for o in meshes:
    require(len(o.vertex_groups)==1 and len(o.data.materials)>0,o.name+' groups or material')
    check_skin(o,o.vertex_groups[0].name)
require(len(meshes)==159,'missing part')
for k in ('.L','.R'):
    c=pb['Forearm'+k].constraints['Two links • reach']
    require(c.type=='IK' and c.target==r and c.subtarget=='Hand'+k and c.chain_count==2 and not c.use_stretch and not c.mute and c.influence==1,'IK setup')
    require(not pb['Hand'+k].bone.use_deform and pb['Hand'+k].parent.name=='Root','target')
    require(any(m.type=='BEVEL' for m in O['Palm'+k].modifiers),'bevel')
for v in pb:require(v.location.length<1e-7 and abs(v.rotation_quaternion.angle)<1e-5,'initial pose '+v.name)
results={'version':b.app.version_string,'bones':len(pb),'bound_meshes':len(meshes),'external_files':0,'threshold':eps,'poses':[]}
names=['Boot.L','Boot.R','Head shell','Eye.L','Eye.R','Beacon','Palm.L','Palm.R']
g=update()
home={n:point(O[n],g) for n in names}
for n in names:error(home[n],O[n].location,'neutral '+n)
def record(label,left=0,right=0,offset=0,copy=None):
    pb['Root'].location=(offset,0,0)
    for k,z,lift in [('.L',1,left),('.R',-1,right)]:
        pb['Hand'+k].location=(-.12*z*lift,-.18*lift,.26*lift)
    dg=update();arm=r.evaluated_get(dg);rp=arm.pose.bones
    cur={n:point(O[n],dg) for n in names}
    row={'name':label,'root_x':offset,'hands':{},'support':{},'error':[]}
    for k,z,lift in [('.L',1,left),('.R',-1,right)]:
        target=V((z*(1.222-.12*lift)+offset,-.313-.18*lift,1.11+.26*lift))
        coords={'target':arm.matrix_world@rp['Hand'+k].head,'wrist':arm.matrix_world@rp['Forearm'+k].tail,'palm':cur['Palm'+k]}
        if copy and k=='.L':coords['new_shell']=point(copy,dg)
        row['hands'][k]={'expected':coord(target),'control_input':coord(pb['Hand'+k].location)}
        for key,v in coords.items():
            row['hands'][k][key]=coord(v);row['error'].append(error(v,target,label+' '+key+k))
        if not lift:row['error'].append(error(cur['Palm'+k],home['Palm'+k]+V((offset,0,0)),'non-target palm'))
    for n,v in cur.items():
        if not n.startswith('Palm'):
            row['support'][n]=coord(v);row['error'].append(error(v,home[n]+V((offset,0,0)),label+n))
    row['max_error']=max(row.pop('error'))
    results['poses'].append(row);print('OK',label,'max error %.9g'%row['max_error'])
record('neutral');record('left',1);record('reset left');record('right',0,1);record('reset right')
record('both',1,1);record('root',offset=.4);record('root and left',1,0,.4);record('reset root')
# Independently predict eye and beacon rotation about the head pivot.
q=Quaternion((0,0,1),math.radians(27))
pb['Head'].rotation_quaternion=Quaternion((0,1,0),math.radians(27))
g=update();pivot=V((0,0,1.86));turn={}
for n,v in home.items():
    target=pivot+q@(v-pivot) if n in ('Beacon','Eye.L','Eye.R','Head shell') else v
    w=point(O[n],g);turn[n]=dict(world=coord(w),error=error(w,target,n))
require((point(O['Beacon'],g)-home['Beacon']).length>.1,'beacon did not move')
results['head_27']=turn
pb['Head'].rotation_quaternion.identity();record('reset head')
# Build an independent shell in memory from the original palm centre.
old=O['Palm.L'];old.hide_render=True;old.hide_set(True)
me=b.data.meshes.new('Octa shell')
me.from_pydata([(.15,0,0),(-.15,0,0),(0,.125,0),(0,-.125,0),(0,0,.118),(0,0,-.118)],[],[(i,j,4) for i,j in [(0,2),(2,1),(1,3),(3,0)]]+[(j,i,5) for i,j in [(0,2),(2,1),(1,3),(3,0)]])
me.update();new=b.data.objects.new('Replacement',me);s.collection.objects.link(new);new.location=old.location.copy()
new.vertex_groups.new(name='Forearm.L').add(list(range(6)),1,'REPLACE')
md=new.modifiers.new('Skin','ARMATURE');md.object=r;check_skin(new,'Forearm.L')
# Compare the hidden original through its evaluated geometry; keep it in the dependency graph.
old.hide_set(False)
record('replacement left',1,copy=new);record('replacement restored',copy=new)
md.show_viewport=False
pb['Hand.L'].location=(-.12,-.18,.26)
dg=update();gap=(point(new,dg)-V((1.102,-.493,1.37))).length
require(gap>.3,'negative test did not detect disconnected shell')
print('EXPECTED DISCONNECT %.8f'%gap);results['disconnected_error']=gap
md.show_viewport=True;record('reconnected',1,copy=new);record('final',copy=new)
results['max_pose_error']=max(x['max_error'] for x in results['poses'])
results['result']='PASS'
out.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n',encoding='utf8')
print('Buoy PASS',len(results['poses']),'poses plus head rotation')
