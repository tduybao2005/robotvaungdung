"""
XEM 3D VUNG LAM VIEC TU DO, xoay bang chuot (VTK - ve bang GPU, xoay muot):
    python3 ~/learnspaces/robot/vung_lam_viec/tu_do/xem_3d.py            # mo cua so
    python3 .../xem_3d.py --luu <thu_muc>                                 # chup PNG, khong mo cua so
1 cua so, 2 nua: trai canhtay_kit_v2, phai canhtay_nhom7 - moi nua xoay rieng.
Chuot trai keo: xoay | cuon / chuot phai keo: phong to | chuot giua: keo | r: ve goc nhin dau.

Vi sao ban matplotlib cu (vung_lam_viec/hinh/xem_3d.py) lag: mplot3d ve ~52k + ~40k diem BANG CPU, moi
lan keo chuot chieu lai + sap xep chieu sau + tron alpha TOAN BO diem (xem do_do_muot.py). Ban nay dung
mat bao (FlyingEdges tren luoi chiem cho) va de card do hoa ve.
Du lieu: du_lieu/*.npz do tinh.py ghi.
"""
import argparse
import os
import sys

import numpy as np

THU_MUC = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, THU_MUC)
import tinh  # noqa: E402

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'        # co dau tieng Viet
MAU_VUNG = ((0.0, '#b7d3f6'), (0.5, '#3987e5'), (1.0, '#104281'))
CAM, CHU, XAM = '#eb6834', '#0b0b0b', '#8a8983'
LAM_MO = 1.0                      # o - do lech chuan lam mo luoi chiem cho truoc khi lay mat bao


def _rgb(h):
    return tuple(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5))


def _chu(vtk, s, x, y, co=12, mau=CHU, dam=False):
    t = vtk.vtkTextActor()
    t.SetInput(s)
    p = t.GetTextProperty()
    p.SetFontFamily(vtk.VTK_FONT_FILE)
    p.SetFontFile(FONT)
    p.SetFontSize(co)
    p.SetColor(*_rgb(mau))
    p.SetBold(dam)
    t.GetPositionCoordinate().SetCoordinateSystemToNormalizedViewport()
    t.SetPosition(x, y)
    return t


def dung_canh(v, tieu_de):
    import vtk
    from vtkmodules.util.numpy_support import numpy_to_vtk
    from scipy import ndimage
    # dem 0 de mat bao kin; lam mo 1 o truoc khi lay mat 0.5: bo bac thang cua luoi o (con lai mat
    # 0.5 cua buoc nhay lam mo van nam dung bien) - khong co buoc nay mat bao co soc ngang / vong tron
    o = ndimage.gaussian_filter(np.pad(v['o'], 3).astype(np.float32), sigma=LAM_MO)
    img = vtk.vtkImageData()
    img.SetDimensions(*o.shape)
    b = v['buoc'] * 1000.0
    img.SetSpacing(b, b, b)
    img.SetOrigin(*((np.asarray(v['goc']) * 1000.0) - 2.5 * b))  # tam o = goc + (i + 0.5) b, dem 3 o
    img.GetPointData().SetScalars(numpy_to_vtk(o.ravel(order='F'), deep=True))
    fe = vtk.vtkFlyingEdges3D()
    fe.SetInputData(img)
    fe.SetValue(0, 0.5)
    mn = vtk.vtkWindowedSincPolyDataFilter()
    mn.SetInputConnection(fe.GetOutputPort())
    mn.SetNumberOfIterations(15)
    mn.SetPassBand(0.1)
    mn.NormalizeCoordinatesOn()
    pt = vtk.vtkPolyDataNormals()
    pt.SetInputConnection(mn.GetOutputPort())
    pt.SplittingOff()
    pt.Update()
    z0, z1 = pt.GetOutput().GetBounds()[4:6]
    cao = vtk.vtkElevationFilter()
    cao.SetInputConnection(pt.GetOutputPort())
    cao.SetLowPoint(0, 0, z0)
    cao.SetHighPoint(0, 0, z1)
    cao.SetScalarRange(z0, z1)
    lut = vtk.vtkColorTransferFunction()
    for f, h in MAU_VUNG:
        lut.AddRGBPoint(z0 + f * (z1 - z0), *_rgb(h))
    mp = vtk.vtkPolyDataMapper()
    mp.SetInputConnection(cao.GetOutputPort())
    mp.SetLookupTable(lut)
    mp.SetScalarRange(z0, z1)
    vung = vtk.vtkActor()
    vung.SetMapper(mp)
    vung.GetProperty().SetSpecular(0.25)
    vung.GetProperty().SetSpecularPower(20)
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    ren.AddActor(vung)
    # mat de z = 0 (luoi xam), truc khop 1, TCP tu the base
    bx = ren.ComputeVisiblePropBounds()
    de = vtk.vtkPlaneSource()
    de.SetOrigin(bx[0], bx[2], 0)
    de.SetPoint1(bx[1], bx[2], 0)
    de.SetPoint2(bx[0], bx[3], 0)
    de.SetResolution(12, 12)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(de.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetRepresentationToWireframe()
    a.GetProperty().SetColor(*_rgb(XAM))
    a.GetProperty().SetLineWidth(1.0)
    ren.AddActor(a)
    truc = vtk.vtkLineSource()
    truc.SetPoint1(0, 0, min(z0, 0) - 60)       # tho ra 2 dau khoi (truc nam trong khoi)
    truc.SetPoint2(0, 0, z1 + 60)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(truc.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*_rgb(CHU))
    a.GetProperty().SetLineWidth(2)
    ren.AddActor(a)
    cau = vtk.vtkSphereSource()
    cau.SetCenter(*(np.asarray(v['tcp_base']) * 1000.0))
    cau.SetRadius(8)
    cau.SetThetaResolution(24)
    cau.SetPhiResolution(16)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(cau.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*_rgb(CAM))
    # TCP base thuong nam TRONG khoi (kit) -> ve o lop tren, chung camera, luon thay
    tren = vtk.vtkRenderer()
    tren.SetLayer(1)
    tren.InteractiveOff()
    tren.SetActiveCamera(ren.GetActiveCamera())
    tren.AddActor(a)
    ren.lop_tren = tren
    ax = vtk.vtkCubeAxesActor()
    ax.SetBounds(ren.ComputeVisiblePropBounds())
    ax.SetCamera(ren.GetActiveCamera())
    ax.SetXTitle('x (mm)')
    ax.SetYTitle('y (mm)')
    ax.SetZTitle('z (mm)')
    for k in range(3):
        ax.GetTitleTextProperty(k).SetColor(*_rgb(CHU))
        ax.GetLabelTextProperty(k).SetColor(*_rgb(CHU))
    ax.GetXAxesLinesProperty().SetColor(*_rgb(XAM))
    ax.GetYAxesLinesProperty().SetColor(*_rgb(XAM))
    ax.GetZAxesLinesProperty().SetColor(*_rgb(XAM))
    ren.AddActor(ax)
    thanh = vtk.vtkScalarBarActor()
    thanh.SetLookupTable(lut)
    thanh.SetTitle('z (mm)')
    thanh.SetNumberOfLabels(5)
    thanh.SetLabelFormat('%.0f')
    thanh.SetWidth(0.08)
    thanh.SetHeight(0.45)
    thanh.SetPosition(0.9, 0.25)
    thanh.GetTitleTextProperty().SetColor(*_rgb(CHU))
    thanh.GetLabelTextProperty().SetColor(*_rgb(CHU))
    ren.AddActor2D(thanh)
    gh = v['gioi_han']
    ren.AddActor2D(_chu(vtk, tieu_de, 0.02, 0.95, 16, dam=True))
    ren.AddActor2D(_chu(vtk, 'Khớp 1–4 trong giới hạn URDF, khớp 5 = 6 = 0 · không sàn (z âm được)', 0.02, 0.915, 11))
    ren.AddActor2D(_chu(vtk, '   '.join('%s %.0f…%.0f°' % (t, np.degrees(gh[t][0]), np.degrees(gh[t][1]))
                                        for t in sorted(gh)), 0.02, 0.885, 11))
    ren.AddActor2D(_chu(vtk, 'Cam: TCP tư thế base (q = 0) · lưới xám: mặt đế z = 0 · đường đen: trục khớp 1',
                        0.02, 0.02, 10))
    cam = ren.GetActiveCamera()
    cam.SetViewUp(0, 0, 1)
    cam.SetPosition(1, -1.4, 0.8)
    cam.SetFocalPoint(0, 0, 0)
    ren.ResetCamera()
    return ren, pt.GetOutput().GetNumberOfPolys()


def _can_man_hinh():
    """VTK ban apt (vtkXOpenGLRenderWindow) can X ca khi ve offscreen: thieu DISPLAY la core dump
    ('bad X server connection') - bao cach sua truoc khi cham toi VTK."""
    if sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise SystemExit('Khong co man hinh (DISPLAY trong): VTK can X de ve, ke ca --luu. Chay trong phien '
                         'do hoa cua may, hoac ssh -X, hoac dat DISPLAY=:0 / :1 cua man hinh dang mo.')


def _doc_ca_hai(thu_muc):
    ra = []
    for ten, _ in tinh.CANH_TAY:
        f = os.path.join(thu_muc, ten + '.npz')
        if not os.path.exists(f):
            raise SystemExit('Chua co %s - chay tinh.py truoc (xem dau file tinh.py).' % f)
        ra.append(tinh.doc(f))
    return ra


def do_toc_do(v, so_khung=60):
    """(ms/khung, so tam giac) - ve offscreen, xoay camera 6 do/khung."""
    import time
    import vtk
    _can_man_hinh()
    ren, n = dung_canh(v, 'do')
    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.SetSize(1600, 900)
    _gan(rw, ren, (0, 0, 1, 1))
    rw.Render()
    t = time.perf_counter()
    for _ in range(so_khung):
        ren.GetActiveCamera().Azimuth(6)
        rw.Render()
    ms = (time.perf_counter() - t) / so_khung * 1000.0
    rw.Finalize()
    return ms, n


def _gan(rw, ren, vp):
    """Them canh (va lop tren cua no) vao cua so, o khung nhin vp = (x0, y0, x1, y1)."""
    rw.SetNumberOfLayers(2)
    for r in (ren, ren.lop_tren):
        r.SetViewport(*vp)
        rw.AddRenderer(r)


def mo(cac_vung, luu=None):
    import vtk
    _can_man_hinh()
    rw = vtk.vtkRenderWindow()
    rw.SetSize(1600, 900)
    rw.SetMultiSamples(4)
    rw.SetWindowName('Vùng làm việc – canhtay_kit_v2 | canhtay_nhom7')
    cac_ren = []
    for k, v in enumerate(cac_vung):
        ren, _ = dung_canh(v, 'Vùng làm việc  %s  (gói %s)' % (v['ten'], v['goi']))
        _gan(rw, ren, (0.5 * k, 0, 0.5 * (k + 1), 1))
        cac_ren.append(ren)
    if luu:
        rw.SetOffScreenRendering(1)
        rw.Render()
        for ten, az in (('truoc', 0), ('sau', 180)):
            for ren in cac_ren:                      # lop tren chung camera - khong xoay 2 lan
                ren.GetActiveCamera().Azimuth(az)
            rw.Render()
            w = vtk.vtkWindowToImageFilter()
            w.SetInput(rw)
            w.Update()
            png = vtk.vtkPNGWriter()
            png.SetFileName(os.path.join(luu, 'vung_tu_do_%s.png' % ten))
            png.SetInputConnection(w.GetOutputPort())
            png.Write()
        rw.Finalize()
        return
    it = vtk.vtkRenderWindowInteractor()
    it.SetRenderWindow(rw)
    it.SetInteractorStyle(vtk.vtkInteractorStyleTrackballCamera())   # tac dong len nua co chuot
    rw.Render()
    it.Start()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--luu', help='chup PNG vao thu muc nay thay vi mo cua so')
    ap.add_argument('--du-lieu', default=os.path.join(THU_MUC, 'du_lieu'))
    a = ap.parse_args(argv)
    mo(_doc_ca_hai(a.du_lieu), a.luu)


if __name__ == '__main__':
    main()
