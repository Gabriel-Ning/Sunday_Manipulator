"""Build standalone instrument/bin assets and the referenced training scene."""
import json
import struct
import xml.etree.ElementTree as ET
from copy import deepcopy

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdLux, Vt
from build_physics import ROOT, usdmesh, vec, numbers

make = ET.SubElement
CONFIG = json.loads((ROOT/'assets/bin/layout.json').read_text())
MASS = .48
BIN_POS = (0, .65, .74)
GOAL = (.46,.32,.75)


def stage_for(name):
    stage = Usd.Stage.CreateNew(str(ROOT/'usd'/f'{name}.usdc'))
    UsdGeom.SetStageUpAxis(stage, 'Z')
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    root = UsdGeom.Xform.Define(stage, '/'+name)
    stage.SetDefaultPrim(root.GetPrim())
    return stage, root


def document(name):
    mj = ET.Element('mujoco', model=name)
    make(mj, 'compiler', angle='radian', meshdir='../meshes', texturedir='../meshes')
    assets = make(mj, 'asset')
    body = make(make(mj,'worldbody'),'body',name=name)
    return mj, assets, body


def save_xml(tree, name):
    ET.indent(tree)
    ET.ElementTree(tree).write(ROOT/'mujoco'/f'{name}.xml',encoding='utf-8',xml_declaration=True)


def box(body, stage, path, label, center, size, rgb, hidden=False):
    opts = dict(group='3',rgba='0 0 0 0') if hidden else dict(rgba=numbers([*rgb,1]))
    make(body,'geom',name=label,type='box',pos=numbers(center),size=numbers(np.array(size)/2),
         contype='2',conaffinity='3',friction='.65 .008 .0002',**opts)
    cube = UsdGeom.Cube.Define(stage,path+'/'+label)
    cube.CreateSizeAttr(1)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([vec(rgb)])
    if hidden:
        cube.CreatePurposeAttr('guide')
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def usd_material(stage, path, part):
    mat = UsdShade.Material.Define(stage,path)
    shader = UsdShade.Shader.Define(stage,path+'/surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    for key in ['roughness','metallic']:
        shader.CreateInput(key,Sdf.ValueTypeNames.Float).Set(part[key])
    color = shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f)
    color.Set(vec(part['color']))
    if part['texture']:
        st = UsdShade.Shader.Define(stage,path+'/uv')
        st.CreateIdAttr('UsdPrimvarReader_float2')
        st.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
        tex = UsdShade.Shader.Define(stage,path+'/image')
        tex.CreateIdAttr('UsdUVTexture')
        tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set('../meshes/panel/'+part['texture'])
        tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
        tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(),'result')
        color.ConnectToSource(tex.ConnectableAPI(),'rgb')
    return mat


def build_panel():
    mj, assets, body = document('panel')
    stage, root = stage_for('panel')
    make(body,'freejoint',name='panel_pose')
    ap = UsdPhysics.MassAPI.Apply(root.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    dims = np.array([.243,.130,.058])
    diag = MASS/12*(dims@dims-dims**2)
    ap.CreateMassAttr(MASS)
    ap.CreateCenterOfMassAttr(vec([0,0,0]))
    ap.CreateDiagonalInertiaAttr(vec(diag))
    make(body,'inertial',mass=str(MASS),pos='0 0 0',diaginertia=numbers(diag))
    folder = ROOT/'meshes/panel'
    for label in [1,2]:
        make(assets,'texture',name=f'label_{label}',type='2d',file=f'panel/label_{label}.png')
    for part in json.loads((folder/'parts.json').read_text()):
        name = part['name']
        path = 'panel/'+name+'.msh'
        make(assets,'mesh',name=name,file=path,inertia='shell')
        color = part['color'] if not part['texture'] else [1,1,1]
        props = dict(texture=part['texture'][:-4]) if part['texture'] else {}
        make(assets,'material',name=name,rgba=numbers([*color,1]),metallic=str(part['metallic']),
             roughness=str(part['roughness']),**props)
        make(body,'geom',name=name,type='mesh',mesh=name,material=name,group='2',contype='0',conaffinity='0')
        with (ROOT/'meshes'/path).open('rb') as stream:
            nv,nn,nt,nf = struct.unpack('<4i',stream.read(16))
            vertices = np.fromfile(stream,'<f4',3*nv).reshape(-1,3)
            stream.seek(nn*12,1)
            uv = np.fromfile(stream,'<f4',2*nt).reshape(-1,2)
            faces = np.fromfile(stream,'<i4',3*nf).reshape(-1,3)
        geom = usdmesh(stage,'/panel/'+name,trimesh.Trimesh(vertices,faces,process=False))
        geom.CreateDisplayColorAttr([vec(part['color'])])
        if nt:
            attr = UsdGeom.PrimvarsAPI(geom).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'vertex')
            attr.Set(Vt.Vec2fArray.FromNumpy(uv))
        material = usd_material(stage,'/panel/Looks/'+name,part)
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(material)
    # Contact proxies include the front face, rear posts and lower mounting tabs.
    proxies=[('glass',(0,.007,.021),(.238,.110,.015)),('housing',(0,.007,.007),(.229,.106,.018))]
    for sign in [-1,1]:
        proxies += [(f'tab_{sign+1}',(sign*.073,-.055,.008),(.048,.019,.012)),
                    (f'post_{sign+1}',(sign*.061,.013,-.013),(.014,.014,.030))]
    for name,center,size in proxies:
        box(body,stage,'/panel',name,center,size,(.02,.02,.02),True)
    stage.GetRootLayer().Save()
    save_xml(mj,'panel')
    return mj


def build_bin():
    mj,assets,body = document('bin')
    stage,root = stage_for('bin')
    nx,ny=CONFIG['columns'],CONFIG['rows']
    dx,dy=CONFIG['pitch_x'],CONFIG['pitch_y']
    w,l,t,h=nx*dx,ny*dy,CONFIG['wall'],CONFIG['outer_height']
    bottom=CONFIG['bottom']
    def add(name,pos,sz,color):
        box(body,stage,'/bin',name,pos,sz,color)
    rim=(.29,.28,.34)
    foam=(.38,.39,.36)
    add('base',(0,0,bottom/2),(w+2*t,l+2*t,bottom),rim)
    for sign in [-1,1]:
        add(f'side_{sign+1}',(sign*(w+t)/2,0,h/2),(t,l+2*t,h),rim)
        add(f'end_{sign+1}',(0,sign*(l+t)/2,h/2),(w,t,h),rim)
    for col in range(1,nx):
        add(f'spine_{col}',(col*dx-w/2,0,h/2),(CONFIG['divider'],l,h),foam)
    for row in range(1,ny):
        for col in range(nx):
            for segment,scale in enumerate([1,.81,.62,.56,.62,.81,1]):
                height=CONFIG['divider_height']*scale
                x=-w/2+col*dx+(segment+.5)*dx/7
                add(f'divider_{row}_{col}_{segment}',(x,row*dy-l/2,bottom+height/2),
                    (dx/7,CONFIG['divider'],height),foam)
    stage.GetRootLayer().Save()
    save_xml(mj,'bin')
    return mj


def workcell(panel, bin_model):
    mj=ET.parse(ROOT/'mujoco/sunday_full.xml').getroot()
    mj.set('model','panel_picking')
    mj.find('compiler').set('texturedir','../meshes')
    stage,root=stage_for('workcell')
    world=mj.find('worldbody')
    stage.DefinePrim('/workcell/robot','Xform').GetReferences().AddReference('sunday_full.usdc')
    UsdPhysics.Scene.Define(stage,'/workcell/physics')
    light=UsdLux.DomeLight.Define(stage,'/workcell/light')
    light.CreateIntensityAttr(650)
    make(world,'light',pos='0 .3 2.6',dir='0 0 -1',diffuse='.75 .75 .75',ambient='.25 .25 .25')
    make(world,'light',pos='0 2 2',dir='0 -1 -.5',diffuse='.7 .7 .7',castshadow='false')
    make(mj.find('asset'),'texture',name='studio',type='skybox',builtin='gradient',
         rgb1='.40 .48 .54',rgb2='.72 .76 .79',width='64',height='384')
    center=(BIN_POS[0]-(CONFIG['columns']-1)*CONFIG['pitch_x']/2,
            BIN_POS[1]-(CONFIG['rows']-1)*CONFIG['pitch_y']/2,
            BIN_POS[2]+CONFIG['bottom']+.068)
    for model,pos,rot in [(bin_model,BIN_POS,0),(panel,center,90)]:
        name=model.get('model')
        mj.find('asset').extend(deepcopy(list(model.find('asset'))))
        node=deepcopy(model.find('worldbody/body'))
        node.set('pos',numbers(pos))
        node.set('euler',numbers([np.deg2rad(rot),0,0]))
        world.append(node)
        ref=UsdGeom.Xform.Define(stage,'/workcell/'+name)
        ref.GetPrim().GetReferences().AddReference(name+'.usdc')
        ref.AddTranslateOp().Set(Gf.Vec3d(*pos))
        ref.AddRotateXOp().Set(rot)
    base=make(world,'body',name='station')
    station=UsdGeom.Xform.Define(stage,'/workcell/station')
    box(base,stage,str(station.GetPath()),'floor',(0,0,-.025),(3,3,.05),(.28,.29,.30))
    table_top = BIN_POS[2]
    box(base,stage,str(station.GetPath()),'bin_table',(0,.65,table_top-.018),(.57,.68,.036),(.35,.37,.38))
    for i,x in enumerate([-.25,.25]):
        for j,y in enumerate([.35,.95]):
            box(base,stage,str(station.GetPath()),f'table_leg_{i}_{j}',(x,y,.35),(.035,.035,.70),(.35,.37,.38))
    box(base,stage,str(station.GetPath()),'belt',(.46,.50,.724),(.30,.84,.034),(.20,.23,.23))
    for j,y in enumerate([.15,.85]):
        box(base,stage,str(station.GetPath()),f'belt_support_{j}',(.46,y,.35),(.21,.042,.70),(.35,.37,.38))
    box(base,stage,str(station.GetPath()),'place_target',GOAL,(.27,.17,.018),(.19,.38,.28))
    make(base,'site',name='place_pose',pos=numbers(np.array(GOAL)+[0,0,.038]),size='.006')
    pose=UsdGeom.Xform.Define(stage,'/workcell/station/place_pose')
    pose.AddTranslateOp().Set(Gf.Vec3d(*GOAL)+Gf.Vec3d(0,0,.038))
    stage.GetRootLayer().Save()
    save_xml(mj,'workcell')


if __name__=='__main__':
    workcell(build_panel(),build_bin())
