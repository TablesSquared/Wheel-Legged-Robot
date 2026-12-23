import os, sys, json
import numpy as np, trimesh, cadquery as cq
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.stdout.reconfigure(encoding='utf-8')

def load_stl(name):
    m = trimesh.load(os.path.join(ROOT, 'stl', name + '.stl'), force='mesh'); m.merge_vertices(); return m

def shape_of(p):
    return p.val() if isinstance(p, cq.Workplane) else p

def to_mesh(p, tol=0.05, ang=0.15):
    v, f = shape_of(p).tessellate(tol, ang)
    m = trimesh.Trimesh([x.toTuple() for x in v], f); m.merge_vertices(); return m

def dist(a, b, n=4000):
    # [cheesecake] one-way surface distance, a sampled onto b
    loc = vtk.vtkCellLocator(); loc.SetDataSet(poly(b)); loc.BuildLocator()
    pts, _ = trimesh.sample.sample_surface(a, n, seed=1)
    c, cid, sid, d2 = [0, 0, 0], vtk.reference(0), vtk.reference(0), vtk.reference(0.0)
    out = []
    for p in pts:
        loc.FindClosestPoint(p, c, cid, sid, d2); out.append(float(d2) ** .5)
    return np.array(out), pts

def check(p, name):
    """Compare solid to vendor STL. Prints worst deviation points in both directions."""
    s, ref, m = shape_of(p), load_stl(name), to_mesh(p)
    r = dict(part=name, valid=bool(s.isValid()), solids=len(s.Solids()), faces=len(s.Faces()),
             vol_err_pct=round(100 * (s.Volume() / ref.volume - 1), 2),
             bbox_err_mm=round(float(np.abs(m.bounds - ref.bounds).max()), 3))
    for k, a, b in (('missing', ref, m), ('extra', m, ref)):
        d, pts = dist(a, b); i = d.argsort()[::-1][:5]
        r[k] = dict(mean=round(float(d.mean()), 3), p99=round(float(np.percentile(d, 99)), 3), max=round(float(d.max()), 3),
                    worst=[pts[j].round(1).tolist() for j in i])
    json.dump(r, open(os.path.join(ROOT, 'check', name + '.json'), 'w'), indent=1); print(json.dumps(r)); return r

def section(mesh, origin, normal):
    """2D outline loops of an STL slice: list of (Nx3) world-coordinate polylines."""
    s = mesh.section(plane_origin=origin, plane_normal=normal); return [] if s is None else s.discrete

def save(p, path):
    cq.exporters.export(cq.Workplane(obj=shape_of(p)), os.path.join(ROOT, path))

def poly(m):
    pd = vtk.vtkPolyData(); pt = vtk.vtkPoints(); pt.SetData(numpy_to_vtk(np.asarray(m.vertices, float), deep=1)); pd.SetPoints(pt)
    f = np.asarray(m.faces); c = np.hstack([np.full((len(f), 1), 3), f]).astype(np.int64).ravel()
    ca = vtk.vtkCellArray(); ca.SetCells(len(f), numpy_to_vtkIdTypeArray(c, deep=1)); pd.SetPolys(ca); return pd

def render(items, path, views=((1, -1.2, .8),), size=(900, 700), up=(0, 0, 1)):
    """items: list of (mesh_or_solid, (r,g,b)[, opacity]). views: camera directions, tiled left to right."""
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.SetMultiSamples(8); win.SetSize(size[0] * len(views), size[1])
    acts = []
    for it in items:
        m = it[0] if isinstance(it[0], trimesh.Trimesh) else to_mesh(it[0])
        n = vtk.vtkPolyDataNormals(); n.SetInputData(poly(m)); n.SetFeatureAngle(30); n.SplittingOn()
        mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(n.GetOutputPort()); mp.ScalarVisibilityOff()
        a = vtk.vtkActor(); a.SetMapper(mp); q = a.GetProperty(); q.SetColor(*it[1]); q.SetSpecular(.25); q.SetSpecularPower(25)
        if len(it) > 2: q.SetOpacity(it[2])
        acts.append(a)
    for i, v in enumerate(views):
        r = vtk.vtkRenderer(); r.SetViewport(i / len(views), 0, (i + 1) / len(views), 1); r.SetBackground(.96, .96, .97)
        for a in acts: r.AddActor(a)
        r.AddLight(l) if (l := vtk.vtkLight()) and l.SetLightTypeToCameraLight() is None and l.SetPosition(.6, .8, 1) is None else 0
        k = vtk.vtkLight(); k.SetLightTypeToHeadlight(); k.SetIntensity(.45); r.AddLight(k)
        win.AddRenderer(r); cam = r.GetActiveCamera(); b = r.ComputeVisiblePropBounds()
        c = [(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2]; cam.SetFocalPoint(c)
        cam.SetPosition(*[c[j] + v[j] * 100 for j in range(3)]); cam.SetViewUp(*((0, 1, 0) if abs(v[0]) + abs(v[1]) < 1e-6 else up)); r.ResetCamera(); cam.Zoom(1.25)
    win.Render(); w = vtk.vtkWindowToImageFilter(); w.SetInput(win); w.ReadFrontBufferOff()
    o = vtk.vtkPNGWriter(); o.SetFileName(os.path.join(ROOT, path)); o.SetInputConnection(w.GetOutputPort()); o.Write()
