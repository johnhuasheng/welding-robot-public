// 六轴弧焊机器人三维模型自动建模 v3（SolidWorks 2025 API, C# 5）：六个关节均设青色回转标识环与端盖，腕部驱动箱、加强筋、螺钉等细节
// 用特征建模（草图 + 拉伸/旋转/扫描/圆角/切除）生成各零件，结构为自主设计，不对应任何商品型号。
// 世界坐标：x 向前，z 向上（与 D-H 模型一致）；SolidWorks 内部 Y 向上，换算 SW=(x, z, -y)。
// 基准面草图坐标（已实测）：前视 (u,v)=(x,z)，法向 -y；上视 (u,v)=(x,y)，法向 +z；右视 (u,v)=(y,z)，法向 +x。
using System;
using System.IO;
using System.Text;
using System.Collections.Generic;
using System.Linq;
using System.Globalization;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

// ---------- 草图轮廓绘制（草图坐标 u,v） ----------
class Prof {
  SketchManager sk;
  public Prof(SketchManager s) { sk = s; }
  public void Line(double u1, double v1, double u2, double v2) { sk.CreateLine(u1, v1, 0, u2, v2, 0); }
  public void Center(double u1, double v1, double u2, double v2) { sk.CreateCenterLine(u1, v1, 0, u2, v2, 0); }
  public void Circle(double u, double v, double r) { sk.CreateCircleByRadius(u, v, 0, r); }
  // 圆弧：给定圆心、起点、终点和弧上一点，自动判定方向
  public void ArcThrough(double cu, double cv, double u1, double v1, double u2, double v2, double um, double vm) {
    double a1 = Math.Atan2(v1 - cv, u1 - cu), a2 = Math.Atan2(v2 - cv, u2 - cu), am = Math.Atan2(vm - cv, um - cu);
    double s = Norm(a2 - a1), m = Norm(am - a1);
    short dir = (short)(m < s ? 1 : -1);
    sk.CreateArc(cu, cv, 0, u1, v1, 0, u2, v2, 0, dir);
  }
  public void Arc(double cu, double cv, double u1, double v1, double u2, double v2, int dir) { sk.CreateArc(cu, cv, 0, u1, v1, 0, u2, v2, 0, (short)dir); }
  static double Norm(double a) { while (a < 0) a += 2 * Math.PI; while (a >= 2 * Math.PI) a -= 2 * Math.PI; return a; }
  public void Poly(params double[] p) {
    int n = p.Length / 2;
    for (int i = 0; i < n; i++) { int j = (i + 1) % n; Line(p[2 * i], p[2 * i + 1], p[2 * j], p[2 * j + 1]); }
  }
  public void RRect(double u0, double u1, double v0, double v1, double r) {
    Line(u0 + r, v0, u1 - r, v0); Arc(u1 - r, v0 + r, u1 - r, v0, u1, v0 + r, 1);
    Line(u1, v0 + r, u1, v1 - r); Arc(u1 - r, v1 - r, u1, v1 - r, u1 - r, v1, 1);
    Line(u1 - r, v1, u0 + r, v1); Arc(u0 + r, v1 - r, u0 + r, v1, u0, v1 - r, 1);
    Line(u0, v1 - r, u0, v0 + r); Arc(u0 + r, v0 + r, u0, v0 + r, u0 + r, v0, 1);
  }
  public void Hex(double u, double v, double rc) {
    var p = new double[12];
    for (int i = 0; i < 6; i++) { double a = Math.PI / 6 + i * Math.PI / 3; p[2 * i] = u + rc * Math.Cos(a); p[2 * i + 1] = v + rc * Math.Sin(a); }
    Poly(p);
  }
  // 锥形长圆（两圆外公切线 + 两端圆弧），用于大臂等连杆侧板
  public void TaperLink(double u1, double v1, double r1, double u2, double v2, double r2) {
    double du = u2 - u1, dv = v2 - v1, d = Math.Sqrt(du * du + dv * dv), eu = du / d, ev = dv / d;
    double c = (r1 - r2) / d, s = Math.Sqrt(1 - c * c);
    double[] mp = { c * eu - s * ev, c * ev + s * eu }, mm = { c * eu + s * ev, c * ev - s * eu };
    double a1u = u1 + r1 * mp[0], a1v = v1 + r1 * mp[1], a2u = u2 + r2 * mp[0], a2v = v2 + r2 * mp[1];
    double b1u = u1 + r1 * mm[0], b1v = v1 + r1 * mm[1], b2u = u2 + r2 * mm[0], b2v = v2 + r2 * mm[1];
    Line(a1u, a1v, a2u, a2v);
    ArcThrough(u2, v2, a2u, a2v, b2u, b2v, u2 + r2 * eu, v2 + r2 * ev);
    Line(b2u, b2v, b1u, b1v);
    ArcThrough(u1, v1, b1u, b1v, a1u, a1v, u1 - r1 * eu, v1 - r1 * ev);
  }
}

// ---------- 棱边信息（世界坐标） ----------
class EInfo { public Edge e; public double[] p0, p1, mid; public bool closed; public double len; }

// ---------- 零件建模器 ----------
class PB {
  public const int XZ = 0, XY = 1, YZ = 2;
  public ModelDoc2 m; FeatureManager fm; SketchManager sk; List<Feature> planes = new List<Feature>();
  public string name; public int link; public double rho; public double[] rgb;
  public int nFeat = 0, nFail = 0;
  static double[] Mat(double[] c) { return new[] { c[0], c[1], c[2], 0.70, 0.90, 0.45, 0.35, 0, 0 }; }

  public PB(SldWorks sw, string tpl, string n, int l, double r, double[] c) {
    name = n; link = l; rho = r; rgb = c;
    m = (ModelDoc2)sw.NewDocument(tpl, 0, 0, 0); fm = m.FeatureManager; sk = m.SketchManager; sk.AddToDB = true;
    for (var f = (Feature)m.FirstFeature(); f != null; f = (Feature)f.GetNextFeature())
      if (f.GetTypeName2() == "RefPlane") planes.Add(f);
  }
  void Log(string what, object f) { nFeat++; if (f == null) { nFail++; Console.WriteLine("    !! {0}: {1} 失败", name, what); } }
  void Color(Feature f, double[] c) { if (f != null && c != null) f.SetMaterialPropertyValues2(Mat(c), 2, null); }

  Feature Sketch(Feature plane, Action<Prof> draw) {
    m.ClearSelection2(true); plane.Select2(false, 0); sk.InsertSketch(true);
    draw(new Prof(sk)); sk.InsertSketch(true);
    return (Feature)m.FeatureByPositionReverse(0);
  }
  // 拉伸/切除：a~b 为沿基准面法线所对应世界坐标轴（前视→y，上视→z，右视→x）的范围
  public Feature Ext(int pl, double a, double b, Action<Prof> draw, double[] color = null, bool cut = false, double draftDeg = 0, bool draftOut = false, string fname = null) {
    double t0, t1;
    if (pl == XZ) { t0 = -Math.Max(a, b); t1 = -Math.Min(a, b); } else { t0 = Math.Min(a, b); t1 = Math.Max(a, b); }
    Sketch(planes[pl], draw);
    int T0 = Math.Abs(t0) < 1e-9 ? 0 : 3; double off = Math.Abs(t0); bool flip = t0 < 0;
    double dr = draftDeg * Math.PI / 180; bool dk = draftDeg > 0;
    Feature f = cut
      ? fm.FeatureCut4(true, false, true, 0, 0, t1 - t0, 0, dk, false, draftOut, false, dr, 0, false, false, false, false, false, true, true, false, false, false, T0, off, flip, false)
      : fm.FeatureExtrusion3(true, false, false, 0, 0, t1 - t0, 0, dk, false, draftOut, false, dr, 0, false, false, false, false, true, true, true, T0, off, flip);
    Log(cut ? "切除" : "拉伸", f); Color(f, color); if (f != null && fname != null) f.Name = fname;
    return f;
  }
  // 旋转：轮廓画在前视基准面 (x,z)，轴线由 (u1,v1)-(u2,v2) 给出
  public Feature Rev(Action<Prof> draw, double u1, double v1, double u2, double v2, double[] color = null, bool cut = false, string fname = null) {
    Sketch(planes[XZ], p => { draw(p); p.Center(u1, v1, u2, v2); });
    Feature f = fm.FeatureRevolve2(true, true, false, cut, false, false, 0, 0, 2 * Math.PI, 0, false, false, 0, 0, 0, 0, 0, true, true, true);
    Log(cut ? "旋转切除" : "旋转", f); Color(f, color); if (f != null && fname != null) f.Name = fname;
    return f;
  }
  // 圆形截面扫描：路径画在给定基准面（或偏置基准面）上
  public Feature Sweep(Feature plane, Action<Prof> path, double dia, double[] color = null, string fname = null) {
    Feature sf = Sketch(plane, path);
    m.ClearSelection2(true); sf.Select2(false, 4);
    Feature f = fm.InsertProtrusionSwept4(false, false, 0, false, false, 0, 0, false, 0, 0, 0, 0, true, true, true, 0, true, true, dia, 0);
    Log("扫描", f); Color(f, color); if (f != null && fname != null) f.Name = fname;
    return f;
  }
  public Feature Plane(int pl) { return planes[pl]; }
  public Feature OffsetPlane(int pl, double world) {   // 与基准面平行、位于给定世界坐标处的基准面
    double t = pl == XZ ? -world : world;
    m.ClearSelection2(true); planes[pl].Select2(false, 0);
    int c = (int)swRefPlaneReferenceConstraints_e.swRefPlaneReferenceConstraint_Distance;
    if (t < 0) c |= (int)swRefPlaneReferenceConstraints_e.swRefPlaneReferenceConstraint_OptionFlip;
    var rp = fm.InsertRefPlane(c, Math.Abs(t), 0, 0, 0, 0);
    Log("基准面", rp);
    return (Feature)rp;
  }

  // ----- 圆角：按棱边几何条件筛选 -----
  public List<EInfo> Edges() {
    var L = new List<EInfo>();
    var bodies = (object[])((PartDoc)m).GetBodies2((int)swBodyType_e.swSolidBody, true);
    if (bodies == null) return L;
    foreach (Body2 b in bodies) foreach (Edge e in (object[])b.GetEdges()) {
      var cp = (double[])e.GetCurveParams2(); var cv = (Curve)e.GetCurve();
      var pm = (double[])cv.Evaluate2((cp[6] + cp[7]) / 2, 0);
      var ei = new EInfo { e = e, p0 = W(cp[0], cp[1], cp[2]), p1 = W(cp[3], cp[4], cp[5]), mid = W(pm[0], pm[1], pm[2]) };
      ei.closed = Dist(ei.p0, ei.p1) < 1e-7; ei.len = cv.GetLength3(cp[6], cp[7]);
      L.Add(ei);
    }
    return L;
  }
  static double[] W(double X, double Y, double Z) { return new[] { X, -Z, Y }; }
  static double Dist(double[] a, double[] b) { double s = 0; for (int i = 0; i < 3; i++) s += (a[i] - b[i]) * (a[i] - b[i]); return Math.Sqrt(s); }
  public int Fillet(double r, Func<EInfo, bool> pick) {
    var sel = new List<EInfo>(); foreach (var ei in Edges()) if (pick(ei)) sel.Add(ei);
    if (sel.Count == 0) { Console.WriteLine("    -- {0}: 圆角 R{1} 无可选棱边", name, r * 1000); return 0; }
    if (TryFillet(sel, r)) return sel.Count;
    int ok = 0;                                   // 整体失败则逐条尝试
    foreach (var ei in sel) {
      bool done = false;
      foreach (var ei2 in Edges()) if (Dist(ei2.mid, ei.mid) < 1e-6) { done = TryFillet(new List<EInfo> { ei2 }, r) || TryFillet(new List<EInfo> { ei2 }, r * 0.5); break; }
      if (done) ok++;
    }
    Console.WriteLine("    -- {0}: 圆角 R{1} 逐条 {2}/{3}", name, r * 1000, ok, sel.Count);
    return ok;
  }
  bool TryFillet(List<EInfo> sel, double r) {
    m.ClearSelection2(true);
    foreach (var ei in sel) ((Entity)ei.e).Select4(true, null);
    var f = fm.FeatureFillet3(195, r, 0, 0, 0, 0, 0, null, null, null, null, null, null, null);
    m.ClearSelection2(true);
    return f != null;
  }
}

class Builder {
  static SldWorks sw; static MathUtility mu;
  static string dir = Directory.GetCurrentDirectory();
  static CultureInfo ci = CultureInfo.InvariantCulture;
  static string tplP;
  // D-H 参数（与 MATLAB wr_params 一致）
  static double[] A = { 0.150, 0.610, 0.120, 0, 0, 0 };
  static double[] AL = { -90, 0, -90, 90, -90, 0 };
  static double[] D = { 0.450, 0, 0, 0.640, 0, 0.100 };
  static double[] OFF = { 0, -90, 0, 0, 0, 0 };

  // 配色（无任何品牌标识）
  static double[] LIGHT = { 0.93, 0.94, 0.95 }, GRAPH = { 0.20, 0.21, 0.23 }, BASEC = { 0.32, 0.33, 0.35 },
                  TEAL = { 0.12, 0.52, 0.60 }, STEEL = { 0.62, 0.64, 0.66 }, SILVER = { 0.76, 0.77, 0.79 },
                  COPPER = { 0.72, 0.45, 0.22 }, BLACK = { 0.10, 0.10, 0.11 };

  static bool Near(double a, double b, double tol = 1e-4) { return Math.Abs(a - b) < tol; }
  static double Rxy(double[] w) { return Math.Sqrt(w[0] * w[0] + w[1] * w[1]); }
  static double Rx(double[] w, double zc) { return Math.Sqrt(w[1] * w[1] + (w[2] - zc) * (w[2] - zc)); }

  // ----- 伺服电机：方法兰 + 机身 + 后端盖 + 接插件盒 -----
  // axis: 0=x,1=y,2=z；O 为法兰安装面中心（世界坐标），sg=+1/-1 为电机伸出方向
  // conn: 接插件盒朝向（草图坐标 0=u, 1=v）及符号
  static void Motor(PB p, int axis, double[] O, int sg, double s, double r, double L, int connAx, int connSg) {
    int pl = axis == 0 ? PB.YZ : axis == 1 ? PB.XZ : PB.XY;
    double cu = axis == 0 ? O[1] : O[0], cv = axis == 2 ? O[1] : O[2], a0 = O[axis];
    Func<double, double> at = k => a0 + sg * k;
    p.Ext(pl, at(0), at(0.014), q => q.RRect(cu - s, cu + s, cv - s, cv + s, 0.008), null, false, 0, false, "电机法兰");
    p.Ext(pl, at(0.012), at(L - 0.022), q => q.Circle(cu, cv, r), null, false, 0, false, "电机机身");
    p.Ext(pl, at(L - 0.024), at(L), q => q.Circle(cu, cv, r * 0.9), BLACK, false, 0, false, "后端盖");
    double ou = connAx == 0 ? connSg * (r - 0.004) : 0, ov = connAx == 1 ? connSg * (r - 0.004) : 0;
    double hu = connAx == 0 ? 0.016 : 0.017, hv = connAx == 1 ? 0.016 : 0.017;
    double bu = cu + ou + (connAx == 0 ? connSg * hu : 0), bv = cv + ov + (connAx == 1 ? connSg * hv : 0);
    p.Ext(pl, at(L - 0.075), at(L - 0.032), q => q.RRect(bu - hu, bu + hu, bv - hv, bv + hv, 0.004), BLACK, false, 0, false, "接插件盒");
    // 圆角：后端盖外圆、法兰四角
    p.Fillet(0.004, e => e.closed && Near(e.p0[axis], at(L), 1e-5));
    p.Fillet(0.003, e => !e.closed && Near(e.p0[axis], at(0.014), 1e-5) && Near(e.p1[axis], at(0.014), 1e-5) && Dist2(e.mid, axis, cu, cv) > r + 0.003);
  }
  // ----- 关节端盖：青色关节标识环 + 石墨色端盖 + 银色中心盖 + 6 个端盖螺钉 -----
  // pl 为草图基准面，a 为安装面世界坐标，sg 为朝外方向，(cu,cv) 为关节轴在草图中的位置
  static void Cap(PB p, int pl, double a, int sg, double cu, double cv, double r) {
    int axis = pl == PB.YZ ? 0 : pl == PB.XZ ? 1 : 2;
    Func<double, double> at = k => a + sg * k;
    p.Ext(pl, at(-0.002), at(0.005), q => { q.Circle(cu, cv, r * 1.20); q.Circle(cu, cv, r * 1.03); }, TEAL, false, 0, false, "关节标识环");
    p.Ext(pl, at(-0.002), at(0.011), q => q.Circle(cu, cv, r), GRAPH, false, 0, false, "关节端盖");
    p.Fillet(r * 0.07, e => e.closed && Near(e.p0[axis], at(0.011), 1e-5) && Near(Dist2(e.p0, axis, cu, cv), r, 2e-4));
    p.Ext(pl, at(0.011), at(0.017), q => q.Circle(cu, cv, r * 0.34), SILVER, false, 0, false, "中心盖");
    p.Ext(pl, at(0.011), at(0.0145), q => { for (int i = 0; i < 6; i++) { double t = Math.PI / 6 + i * Math.PI / 3; q.Hex(cu + 0.69 * r * Math.Cos(t), cv + 0.69 * r * Math.Sin(t), Math.Max(0.0035, 0.075 * r)); } }, STEEL, false, 0, false, "端盖螺钉");
  }
  // 绕 z 轴的回转体圆环（用于关节分界处的色环、密封环）
  static void RingZ(PB p, double r0, double r1, double z0, double z1, double[] c, string n) { p.Rev(q => q.Poly(r0, z0, r1, z0, r1, z1, r0, z1), 0, 0, 0, 1, c, false, n); }
  // 绕 x 轴（z=zc）的回转体圆环
  static void RingX(PB p, double x0, double x1, double r0, double r1, double zc, double[] c, string n) { p.Rev(q => q.Poly(x0, zc + r0, x1, zc + r0, x1, zc + r1, x0, zc + r1), 0, zc, 1, zc, c, false, n); }

  static double Dist2(double[] w, int axis, double cu, double cv) {
    double u = axis == 0 ? w[1] : w[0], v = axis == 2 ? w[1] : w[2];
    return Math.Sqrt((u - cu) * (u - cu) + (v - cv) * (v - cv));
  }

  // ======================= 各零件 =======================
  static void L0(PB p) {           // 底座：铸铁，地脚板 + 旋转体立柱 + 法兰螺栓 + 电缆接口盒
    p.Ext(PB.XY, 0, 0.025, q => q.RRect(-0.22, 0.22, -0.22, 0.22, 0.035), null, false, 0, false, "地脚板");
    p.Fillet(0.004, e => Near(e.mid[2], 0.025) && !e.closed);
    p.Rev(q => q.Poly(0, 0.025, 0.19, 0.025, 0.19, 0.048, 0.163, 0.048, 0.155, 0.062, 0.155, 0.200, 0.172, 0.206, 0.172, 0.230, 0, 0.230),
          0, 0, 0, 1, null, false, "立柱");
    p.Rev(q => q.Poly(0, 0.045, 0.128, 0.045, 0.128, 0.212, 0, 0.212), 0, 0, 0, 1, null, true, "立柱内腔");
    p.Fillet(0.004, e => e.closed && Near(e.p0[2], 0.048) && Near(Rxy(e.p0), 0.19, 1e-3));
    p.Fillet(0.010, e => e.closed && Near(e.p0[2], 0.062, 2e-3));
    // 立柱加强筋（+x、±y 三处；-x 处为电缆接口盒）
    Action<Prof> ribX = q => q.Poly(0.150, 0.048, 0.186, 0.048, 0.186, 0.062, 0.157, 0.170, 0.150, 0.170);
    p.Ext(PB.XZ, -0.008, 0.008, ribX, null, false, 0, false, "加强筋+x");
    p.Ext(PB.YZ, -0.008, 0.008, q => q.Poly(0.150, 0.048, 0.186, 0.048, 0.186, 0.062, 0.157, 0.170, 0.150, 0.170), null, false, 0, false, "加强筋+y");
    p.Ext(PB.YZ, -0.008, 0.008, q => q.Poly(-0.150, 0.048, -0.186, 0.048, -0.186, 0.062, -0.157, 0.170, -0.150, 0.170), null, false, 0, false, "加强筋-y");
    p.Fillet(0.003, e => !e.closed && Near(Math.Abs(e.mid[0]) < 0.01 ? Math.Abs(e.mid[0]) : Math.Abs(e.mid[1]), 0.008, 1e-4) && e.mid[2] > 0.07 && e.mid[2] < 0.17 && Rxy(e.mid) > 0.156);
    // 地脚螺栓（垫圈 + 六角头）
    p.Ext(PB.XY, 0.025, 0.029, q => { foreach (int sx in new[] { -1, 1 }) foreach (int sy in new[] { -1, 1 }) q.Circle(0.18 * sx, 0.18 * sy, 0.020); }, STEEL, false, 0, false, "垫圈");
    p.Ext(PB.XY, 0.029, 0.041, q => { foreach (int sx in new[] { -1, 1 }) foreach (int sy in new[] { -1, 1 }) q.Hex(0.18 * sx, 0.18 * sy, 0.0155); }, STEEL, false, 0, false, "地脚螺栓");
    // 立柱法兰上的 8 个螺栓
    p.Ext(PB.XY, 0.048, 0.056, q => { for (int i = 0; i < 8; i++) { double a = Math.PI / 8 + i * Math.PI / 4; q.Hex(0.177 * Math.Cos(a), 0.177 * Math.Sin(a), 0.0075); } }, STEEL, false, 0, false, "法兰螺栓");
    // 电缆接口盒与两个圆形航空插头
    p.Ext(PB.YZ, -0.205, -0.135, q => q.RRect(-0.055, 0.055, 0.075, 0.155, 0.012), null, false, 0, false, "接口盒");
    p.Fillet(0.006, e => Near(e.mid[0], -0.205) && !e.closed);
    p.Ext(PB.YZ, -0.214, -0.205, q => { q.Circle(-0.026, 0.115, 0.017); q.Circle(0.026, 0.115, 0.017); }, BLACK, false, 0, false, "插座");
    p.Ext(PB.YZ, -0.232, -0.214, q => { q.Circle(-0.026, 0.115, 0.013); q.Circle(0.026, 0.115, 0.013); }, BLACK, false, 0, false, "插头");
  }

  static void L1(PB p) {           // 腰座：铝合金铸件
    p.Rev(q => q.Poly(0, 0.230, 0.172, 0.230, 0.172, 0.262, 0.162, 0.274, 0, 0.274), 0, 0, 0, 1, null, false, "回转台");
    p.Ext(PB.XZ, -0.115, 0.115, q => {
      q.Line(-0.12, 0.272, 0.235, 0.272); q.Line(0.235, 0.272, 0.285, 0.45);
      q.ArcThrough(0.15, 0.45, 0.285, 0.45, 0.015, 0.45, 0.15, 0.585);
      q.Line(0.015, 0.45, -0.12, 0.372); q.Line(-0.12, 0.372, -0.12, 0.272);
    }, null, false, 0, false, "肩部壳体");
    p.Fillet(0.028, e => !e.closed && Near(e.p0[1], -e.p1[1], 1e-4) && Near(Math.Abs(e.p0[1]), 0.115) && e.mid[2] > 0.30);
    p.Fillet(0.016, e => Near(Math.Abs(e.mid[1]), 0.115) && e.mid[2] > 0.285);
    p.Fillet(0.006, e => e.closed && Near(e.p0[2], 0.262, 1e-3));
    RingZ(p, 0.150, 0.1765, 0.236, 0.250, TEAL, "J1标识环");          // J1 回转分界色环
    // J2 轴承座（-y 侧）与 J2 电机安装座（+y 侧）
    p.Ext(PB.XZ, -0.152, -0.115, q => q.Circle(0.15, 0.45, 0.118), null, false, 0, false, "J2轴承座");
    p.Ext(PB.XZ, -0.157, -0.152, q => q.Circle(0.15, 0.45, 0.100), GRAPH, false, 0, false, "J2密封圈");
    p.Ext(PB.XZ, -0.142, -0.130, q => { q.Circle(0.15, 0.45, 0.1235); q.Circle(0.15, 0.45, 0.110); }, TEAL, false, 0, false, "J2标识环");
    p.Ext(PB.XZ, 0.115, 0.130, q => q.Circle(0.15, 0.45, 0.085), null, false, 0, false, "J2电机座");
    p.Fillet(0.005, e => e.closed && (Near(e.p0[1], -0.152) || Near(e.p0[1], 0.130)));
    // J1 电机托架 + 加强筋
    p.Ext(PB.XY, 0.300, 0.335, q => q.RRect(-0.228, -0.100, -0.058, 0.058, 0.022), null, false, 0, false, "J1电机托架");
    p.Ext(PB.XZ, -0.012, 0.012, q => q.Poly(-0.118, 0.276, -0.118, 0.300, -0.205, 0.300), null, false, 0, false, "加强筋");
    p.Fillet(0.004, e => Near(e.mid[2], 0.335) && e.mid[0] < -0.12);
    // 内腔（铸件壁厚约 20 mm）
    p.Ext(PB.XZ, -0.100, 0.100, q => q.Poly(-0.100, 0.290, 0.215, 0.290, 0.262, 0.440, 0.231, 0.531, 0.150, 0.565, 0.069, 0.531, 0.035, 0.450, -0.100, 0.360), null, true, 0, false, "壳体内腔");
    p.Rev(q => q.Poly(0, 0.240, 0.150, 0.240, 0.150, 0.262, 0, 0.262), 0, 0, 0, 1, null, true, "回转台内腔");
  }

  static void L2(PB p) {           // 大臂：锥形侧置板式铸件，中空，外侧装饰盖板
    p.Ext(PB.XZ, -0.235, -0.155, q => q.TaperLink(0.15, 0.45, 0.125, 0.15, 1.06, 0.100), null, false, 0, false, "大臂");
    p.Fillet(0.022, e => Near(e.mid[1], -0.235) || Near(e.mid[1], -0.155));
    p.Ext(PB.XZ, -0.220, -0.170, q => q.TaperLink(0.15, 0.47, 0.098, 0.15, 1.04, 0.075), null, true, 0, false, "大臂内腔");
    p.Ext(PB.XZ, -0.243, -0.235, q => q.TaperLink(0.15, 0.60, 0.072, 0.15, 0.93, 0.056), BASEC, false, 0, false, "检修盖板");
    p.Fillet(0.004, e => Near(e.mid[1], -0.243));
    p.Ext(PB.XZ, -0.2465, -0.243, q => { q.Hex(0.15, 0.560, 0.0045); q.Hex(0.15, 0.970, 0.0045); q.Hex(0.103, 0.765, 0.0045); q.Hex(0.197, 0.765, 0.0045); }, STEEL, false, 0, false, "盖板螺钉");
    Cap(p, PB.XZ, -0.235, -1, 0.15, 0.45, 0.074);      // J2 外侧端盖
    Cap(p, PB.XZ, -0.235, -1, 0.15, 1.06, 0.062);      // J3 外侧端盖
  }

  static void L3(PB p) {           // 小臂座（肘部壳体）
    p.Ext(PB.XZ, -0.115, 0.115, q => q.Circle(0.15, 1.06, 0.110), null, false, 0, false, "J3轮毂");
    p.Ext(PB.XZ, -0.115, 0.115, q => q.RRect(0.035, 0.335, 1.080, 1.292, 0.045), null, false, 0, false, "肘部壳体");
    p.Fillet(0.020, e => !e.closed && Near(Math.Abs(e.p0[1]), 0.115) && Near(e.p0[1], -e.p1[1], 1e-4));
    p.Fillet(0.014, e => Near(Math.Abs(e.mid[1]), 0.115));
    p.Ext(PB.XZ, -0.155, -0.115, q => q.Circle(0.15, 1.06, 0.100), null, false, 0, false, "J3轴承座");
    p.Ext(PB.XZ, 0.115, 0.127, q => q.Circle(0.15, 1.06, 0.075), null, false, 0, false, "J3电机座");
    p.Ext(PB.YZ, 0.335, 0.362, q => q.Circle(0, 1.18, 0.090), null, false, 0, false, "J4轴承座");
    p.Ext(PB.YZ, 0.022, 0.040, q => q.Circle(0, 1.18, 0.058), null, false, 0, false, "J4电机座");
    p.Fillet(0.005, e => e.closed && (Near(e.p0[1], -0.155) || Near(e.p0[0], 0.362) || Near(e.p0[0], 0.022)));
    p.Ext(PB.XZ, -0.142, -0.130, q => { q.Circle(0.15, 1.06, 0.1065); q.Circle(0.15, 1.06, 0.094); }, TEAL, false, 0, false, "J3标识环");
    // 肘部两侧石墨色嵌板与 J4 轴承座螺钉
    p.Ext(PB.XZ, 0.115, 0.118, q => q.RRect(0.215, 0.315, 1.105, 1.265, 0.022), BASEC, false, 0, false, "侧嵌板+");
    p.Ext(PB.XY, 1.292, 1.294, q => q.RRect(0.250, 0.318, -0.085, 0.085, 0.015), BASEC, false, 0, false, "顶部嵌板");    p.Ext(PB.XY, 1.292, 1.300, q => { q.RRect(0.085, 0.135, -0.06, 0.06, 0.01); q.RRect(0.180, 0.230, -0.06, 0.06, 0.01); }, GRAPH, false, 0, false, "送丝机垫块");
    p.Ext(PB.XY, 1.292, 1.306, q => q.Circle(0.298, 0, 0.021), GRAPH, false, 0, false, "电缆密封接头");
    p.Ext(PB.XZ, -0.100, 0.100, q => q.RRect(0.055, 0.318, 1.095, 1.277, 0.030), null, true, 0, false, "壳体内腔");
    p.Ext(PB.XZ, -0.100, 0.100, q => q.Circle(0.15, 1.06, 0.093), null, true, 0, false, "轮毂内腔");
  }

  static void F1(PB p) {           // 送丝机：箱体 + 侧盖 + 进丝/出丝接头 + 送丝软管
    p.Ext(PB.XY, 1.300, 1.310, q => q.RRect(0.025, 0.255, -0.070, 0.070, 0.010), null, false, 0, false, "底板");
    p.Ext(PB.XZ, -0.072, 0.072, q => q.RRect(0.030, 0.250, 1.310, 1.425, 0.026), null, false, 0, false, "箱体");
    p.Ext(PB.XZ, 0.072, 0.078, q => q.RRect(0.050, 0.230, 1.327, 1.408, 0.020), LIGHT, false, 0, false, "侧盖");
    p.Fillet(0.003, e => Near(e.mid[1], 0.078));
    p.Ext(PB.XZ, 0.078, 0.088, q => { q.Circle(0.072, 1.367, 0.009); q.Circle(0.208, 1.367, 0.009); }, STEEL, false, 0, false, "锁紧旋钮");
    p.Ext(PB.YZ, 0.008, 0.030, q => q.Circle(0, 1.367, 0.012), STEEL, false, 0, false, "进丝接头");
    p.Ext(PB.YZ, 0.250, 0.268, q => q.Circle(0, 1.360, 0.017), STEEL, false, 0, false, "出丝接头");
    p.Sweep(p.Plane(PB.XZ), q => {
      q.Line(0.264, 1.360, 0.272, 1.360);
      q.Arc(0.272, 1.334, 0.272, 1.360, 0.298, 1.334, -1);
      q.Line(0.298, 1.334, 0.298, 1.303);
    }, 0.026, BLACK, "送丝软管");
  }

  static void L4(PB p) {           // 小臂：旋转成形的锥形空心管 + 腕部叉架
    // J4 回转套环（与肘部 J4 轴承座留 2 mm 分界缝）+ 锥形空心管
    p.Rev(q => q.Poly(0.364, 1.220, 0.364, 1.274, 0.392, 1.274, 0.392, 1.268, 0.412, 1.268, 0.660, 1.242, 0.700, 1.242, 0.700, 1.220), 0, 1.18, 1, 1.18, null, false, "小臂管");
    RingX(p, 0.367, 0.389, 0.080, 0.0965, 1.18, TEAL, "J4标识环");
    p.Fillet(0.004, e => e.closed && Near(e.p0[0], 0.364) && Rx(e.p0, 1.18) > 0.09);
    p.Ext(PB.YZ, 0.690, 0.722, q => q.RRect(-0.083, 0.083, 1.118, 1.242, 0.022), null, false, 0, false, "叉架过渡块");
    Action<Prof> prong = q => { q.Line(0.705, 1.120, 0.790, 1.120); q.ArcThrough(0.79, 1.18, 0.790, 1.120, 0.790, 1.240, 0.850, 1.18); q.Line(0.790, 1.240, 0.705, 1.240); q.Line(0.705, 1.240, 0.705, 1.120); };
    p.Ext(PB.XZ, 0.045, 0.083, prong, null, false, 0, false, "叉臂+");
    p.Ext(PB.XZ, -0.083, -0.045, prong, null, false, 0, false, "叉臂-");
    p.Fillet(0.008, e => Near(Math.Abs(e.mid[1]), 0.083) && e.mid[0] > 0.70);
    p.Fillet(0.010, e => Near(e.mid[0], 0.690) && !e.closed);
    Cap(p, PB.XZ, 0.083, 1, 0.79, 1.18, 0.044);         // J5 两侧端盖
    Cap(p, PB.XZ, -0.083, -1, 0.79, 1.18, 0.044);
    // 腕部驱动箱：圆角箱体罩住 J5/J6 伺服电机，内部掏空，两侧检修盖
    p.Ext(PB.XZ, -0.050, 0.050, q => q.RRect(0.398, 0.578, 0.950, 1.138, 0.032), null, false, 0, false, "腕部驱动箱");
    p.Fillet(0.012, e => Near(Math.Abs(e.mid[1]), 0.050) && e.mid[2] < 1.12);
    p.Ext(PB.XZ, -0.044, 0.044, q => q.RRect(0.404, 0.572, 0.956, 1.085, 0.026), null, true, 0, false, "驱动箱内腔");
    foreach (int sy in new[] { -1, 1 }) {
      p.Ext(PB.XZ, sy * 0.050, sy * 0.0525, q => q.RRect(0.425, 0.551, 0.980, 1.100, 0.016), BASEC, false, 0, false, sy > 0 ? "检修盖+" : "检修盖-");
      p.Ext(PB.XZ, sy * 0.0525, sy * 0.0545, q => { foreach (double u in new[] { 0.437, 0.539 }) foreach (double v in new[] { 0.992, 1.088 }) q.Hex(u, v, 0.0035); }, STEEL, false, 0, false, sy > 0 ? "检修盖螺钉+" : "检修盖螺钉-");
    }
  }

  static void L5(PB p) {           // 腕部（J5 俯仰）：轮毂 + J6 回转壳体
    p.Ext(PB.XZ, -0.044, 0.044, q => q.Circle(0.79, 1.18, 0.055), null, false, 0, false, "J5轮毂");
    p.Rev(q => q.Poly(0.790, 1.180, 0.790, 1.223, 0.840, 1.223, 0.852, 1.214, 0.860, 1.214, 0.860, 1.180), 0.7, 1.18, 1.0, 1.18, null, false, "J6壳体");
    p.Fillet(0.008, e => Near(Math.Abs(e.mid[1]), 0.044));
    RingX(p, 0.852, 0.860, 0.025, 0.0365, 1.18, GRAPH, "J6油封");
  }

  static void L6(PB p) {           // 法兰（J6 回转）：青色标识环 + 钢制法兰 + 6 个安装螺钉
    p.Rev(q => q.Poly(0.861, 1.180, 0.861, 1.227, 0.869, 1.227, 0.869, 1.180), 0.8, 1.18, 1.0, 1.18, TEAL, false, "J6标识环");
    p.Rev(q => q.Poly(0.869, 1.180, 0.869, 1.232, 0.886, 1.232, 0.890, 1.228, 0.890, 1.180), 0.8, 1.18, 1.0, 1.18, null, false, "法兰盘");
    p.Rev(q => q.Poly(0.858, 1.180, 0.858, 1.202, 0.895, 1.202, 0.895, 1.180), 0.8, 1.18, 1.0, 1.18, null, true, "中空过线孔");
    p.Ext(PB.YZ, 0.890, 0.8935, q => { for (int i = 0; i < 6; i++) { double t = i * Math.PI / 3; q.Hex(0.0465 * Math.Cos(t), 1.18 + 0.0465 * Math.Sin(t), 0.0034); } }, BLACK, false, 0, false, "法兰螺钉");
  }

  static void T1(PB p) {           // 焊枪：防碰撞传感器 + 枪体 + 鹅颈弯管(22°) + 喷嘴；TCP 与 D-H 工具变换一致
    double c22 = Math.Cos(22 * Math.PI / 180), s22 = Math.Sin(22 * Math.PI / 180);
    p.Rev(q => q.Poly(0.890, 1.180, 0.890, 1.222, 0.936, 1.222, 0.948, 1.210, 0.950, 1.210, 0.950, 1.180), 0.8, 1.18, 1.0, 1.18, GRAPH, false, "防碰撞传感器");
    p.Rev(q => q.Poly(0.950, 1.180, 0.950, 1.204, 0.962, 1.204, 0.962, 1.200, 0.995, 1.200, 1.012, 1.190, 1.012, 1.180), 0.8, 1.18, 1.0, 1.18, null, false, "枪体");
    p.Ext(PB.YZ, 0.966, 0.988, q => q.RRect(-0.029, 0.029, 1.151, 1.211, 0.009), STEEL, false, 0, false, "枪颈夹持座");
    p.Ext(PB.XY, 1.211, 1.219, q => { q.Hex(0.977, -0.014, 0.0055); q.Hex(0.977, 0.014, 0.0055); }, BLACK, false, 0, false, "夹紧螺钉");    double Rb = 0.06, Lt = Rb * Math.Tan(11 * Math.PI / 180);
    double tx = 1.15 + 0.12 * c22, tz = 1.18 + 0.12 * s22;            // TCP
    double ex = tx - 0.050 * c22, ez = tz - 0.050 * s22;               // 弯管末端
    p.Sweep(p.Plane(PB.XZ), q => {
      q.Line(1.010, 1.18, 1.15 - Lt, 1.18);
      q.Arc(1.15 - Lt, 1.18 + Rb, 1.15 - Lt, 1.18, 1.15 + Lt * c22, 1.18 + Lt * s22, 1);
      q.Line(1.15 + Lt * c22, 1.18 + Lt * s22, ex, ez);
    }, 0.026, SILVER, "鹅颈弯管");
    // 喷嘴与导电嘴：沿 22° 斜轴旋转
    double[][] pr = { new[] { 0, 0.0 }, new[] { 0, 0.0135 }, new[] { 0.008, 0.0135 }, new[] { 0.036, 0.0108 }, new[] { 0.042, 0.0090 }, new[] { 0.042, 0.0042 }, new[] { 0.050, 0.0030 }, new[] { 0.050, 0.0 } };
    var pts = new double[pr.Length * 2];
    for (int i = 0; i < pr.Length; i++) { pts[2 * i] = ex + pr[i][0] * c22 - pr[i][1] * s22; pts[2 * i + 1] = ez + pr[i][0] * s22 + pr[i][1] * c22; }
    p.Rev(q => q.Poly(pts), ex, ez, ex + 0.1 * c22, ez + 0.1 * s22, COPPER, false, "喷嘴");
  }

  static void W1(PB p) {
    p.Ext(PB.XY, 0, 0.150, q => q.RRect(0.725, 1.135, -0.275, 0.215, 0.01), GRAPH, false, 0, false, "工作台机架");
    p.Ext(PB.XY, 0.150, 0.180, q => q.RRect(0.700, 1.160, -0.300, 0.240, 0.012), null, false, 0, false, "台面");
    p.Fillet(0.004, e => Near(e.mid[2], 0.18));
  }
  static void W2(PB p) {
    p.Ext(PB.XY, 0.180, 0.200, q => q.RRect(0.720, 1.120, -0.280, 0.200, 0.004), null, false, 0, false, "工件");
  }
  static void W3(PB p) {
    var pl = p.OffsetPlane(PB.XY, 0.201);
    p.Sweep(pl, q => { q.Line(0.85, -0.20, 0.85, 0.04); q.Arc(0.93, 0.04, 0.85, 0.04, 1.01, 0.04, -1); }, 0.008, null, "焊缝");
  }

  // ======================= 质量属性、装配、出图 =======================
  static string F(double v) { return v.ToString("G10", ci); }
  static string Save(PB p, StringBuilder js) {
    var m = p.m;
    m.MaterialPropertyValues = new[] { p.rgb[0], p.rgb[1], p.rgb[2], 0.70, 0.90, 0.45, 0.35, 0, 0 };
    m.EditRebuild3();
    MassProperty mp = (MassProperty)m.Extension.CreateMassProperty();
    double dens = mp.Density, mass0 = mp.Mass, vol = mp.Volume, k = p.rho / dens;
    double[] com = (double[])mp.CenterOfMass; double[] I = (double[])mp.GetMomentOfInertia(0);
    double[] cw = { com[0], -com[2], com[1] };
    double[,] R = { { 1, 0, 0 }, { 0, 0, -1 }, { 0, 1, 0 } }; double[,] Is = new double[3, 3], Iw = new double[3, 3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Is[i, j] = I[3 * i + j] * k;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { double s = 0; for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) s += R[i, a] * Is[a, b] * R[j, b]; Iw[i, j] = s; }
    js.AppendFormat(ci, "  {{\"name\":\"{0}\",\"link\":{1},\"rho\":{2},\"volume\":{3},\"mass\":{4},\"com\":[{5},{6},{7}],\"Ic\":[{8},{9},{10},{11},{12},{13},{14},{15},{16}]}},\n",
      p.name, p.link, F(p.rho), F(vol), F(mass0 * k), F(cw[0]), F(cw[1]), F(cw[2]),
      F(Iw[0, 0]), F(Iw[0, 1]), F(Iw[0, 2]), F(Iw[1, 0]), F(Iw[1, 1]), F(Iw[1, 2]), F(Iw[2, 0]), F(Iw[2, 1]), F(Iw[2, 2]));
    int nb = ((object[])((PartDoc)m).GetBodies2(0, true) ?? new object[0]).Length;
    string path = Path.Combine(dir, "parts", p.name + ".SLDPRT"); int e = 0, w = 0;
    m.Extension.SaveAs(path, 0, 1, null, ref e, ref w);
    sw.CloseDoc(m.GetTitle());
    Console.WriteLine("part {0}: 特征 {1}（失败 {2}），实体 {3}，质量 {4:F3} kg", p.name, p.nFeat, p.nFail, nb, mass0 * k);
    return path;
  }

  static double[,] Mul(double[,] a, double[,] b) { var r = new double[4, 4]; for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { double s = 0; for (int k = 0; k < 4; k++) s += a[i, k] * b[k, j]; r[i, j] = s; } return r; }
  static double[,] DH(int i, double qdeg) {
    double th = (qdeg + OFF[i]) * Math.PI / 180, al = AL[i] * Math.PI / 180; double ct = Math.Cos(th), st = Math.Sin(th), ca = Math.Cos(al), sa = Math.Sin(al);
    return new double[,] { { ct, -st * ca, st * sa, A[i] * ct }, { st, ct * ca, -ct * sa, A[i] * st }, { 0, sa, ca, D[i] }, { 0, 0, 0, 1 } };
  }
  static double[,] Inv(double[,] T) { var r = new double[4, 4]; for (int i = 0; i < 3; i++) { for (int j = 0; j < 3; j++) r[i, j] = T[j, i]; r[i, 3] = -(T[0, i] * T[0, 3] + T[1, i] * T[1, 3] + T[2, i] * T[2, 3]); } r[3, 3] = 1; return r; }
  static double[][,] Frames(double[] q) { var Fm = new double[7][,]; Fm[0] = new double[,] { { 1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } }; for (int i = 0; i < 6; i++) Fm[i + 1] = Mul(Fm[i], DH(i, q[i])); return Fm; }
  static void Place(Component2 comp, double[,] Mw) {
    double[,] Sm = { { 1, 0, 0, 0 }, { 0, 0, 1, 0 }, { 0, -1, 0, 0 }, { 0, 0, 0, 1 } };
    double[,] Si = { { 1, 0, 0, 0 }, { 0, 0, -1, 0 }, { 0, 1, 0, 0 }, { 0, 0, 0, 1 } };
    double[,] M = Mul(Mul(Sm, Mw), Si);
    double[] arr = { M[0, 0], M[1, 0], M[2, 0], M[0, 1], M[1, 1], M[2, 1], M[0, 2], M[1, 2], M[2, 2], M[0, 3], M[1, 3], M[2, 3], 1, 0, 0, 0 };
    comp.Transform2 = (MathTransform)mu.CreateTransform(arr);
  }
  static void Render(ModelDoc2 m, string png, int view, bool edges) {
    var ext = m.Extension;
    ext.SetUserPreferenceToggle((int)swUserPreferenceToggle_e.swViewDisplayHideAllTypes, 0, true);
    m.ShowNamedView2("", view); m.ViewZoomtofit2();
    ModelView mv = (ModelView)m.ActiveView;
    mv.DisplayMode = edges ? (int)swViewDisplayMode_e.swViewDisplayMode_ShadedWithEdges : (int)swViewDisplayMode_e.swViewDisplayMode_Shaded;
    m.GraphicsRedraw2();
    int e = 0, w = 0; bool ok = ext.SaveAs(png, 0, 1, null, ref e, ref w);
    Console.WriteLine("render {0}: {1}", Path.GetFileName(png), ok);
  }

  [STAThread]
  static void Main(string[] args) {
    try { sw = (SldWorks)Marshal.GetActiveObject("SldWorks.Application"); }
    catch { sw = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application")); }
    sw.Visible = true;
    // 有未保存修改的文档时停止，避免关闭用户正在编辑的文件
    for (var d = (ModelDoc2)sw.GetFirstDocument(); d != null; d = (ModelDoc2)d.GetNext())
      if (d.GetSaveFlag()) { Console.WriteLine("已打开的文档有未保存修改，停止：" + d.GetTitle()); return; }
    sw.CloseAllDocuments(true); mu = (MathUtility)sw.GetMathUtility();
    Directory.CreateDirectory(Path.Combine(dir, "parts")); Directory.CreateDirectory(Path.Combine(dir, "render"));
    tplP = sw.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplatePart);
    string tplA = sw.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly);

    var spec = new List<Tuple<string, int, double, double[], Action<PB>>> {
      Tuple.Create("L0_底座", 0, 7850.0, BASEC, (Action<PB>)L0),
      Tuple.Create("L1_腰座", 1, 2700.0, LIGHT, (Action<PB>)L1),
      Tuple.Create("M1_J1电机", 1, 3000.0, GRAPH, (Action<PB>)(p => Motor(p, 2, new[] { -0.165, 0, 0.335 }, 1, 0.046, 0.040, 0.150, 0, -1))),
      Tuple.Create("M2_J2电机", 1, 3000.0, GRAPH, (Action<PB>)(p => Motor(p, 1, new[] { 0.15, 0.130, 0.45 }, 1, 0.056, 0.050, 0.160, 1, 1))),
      Tuple.Create("L2_大臂", 2, 2700.0, LIGHT, (Action<PB>)L2),
      Tuple.Create("L3_小臂座", 3, 2700.0, LIGHT, (Action<PB>)L3),
      Tuple.Create("M3_J3电机", 3, 3000.0, GRAPH, (Action<PB>)(p => Motor(p, 1, new[] { 0.15, 0.127, 1.06 }, 1, 0.046, 0.042, 0.140, 1, -1))),
      Tuple.Create("M4_J4电机", 3, 3000.0, GRAPH, (Action<PB>)(p => Motor(p, 0, new[] { 0.022, 0, 1.18 }, -1, 0.040, 0.036, 0.130, 1, 1))),
      Tuple.Create("F1_送丝机", 3, 1500.0, GRAPH, (Action<PB>)F1),
      Tuple.Create("L4_小臂", 4, 2700.0, LIGHT, (Action<PB>)L4),
      Tuple.Create("M5_J5J6电机", 4, 3000.0, GRAPH, (Action<PB>)(p => Motor(p, 0, new[] { 0.405, 0, 1.025 }, 1, 0.036, 0.033, 0.150, 1, -1))),
      Tuple.Create("L5_腕部", 5, 2700.0, LIGHT, (Action<PB>)L5),
      Tuple.Create("L6_法兰", 6, 7850.0, STEEL, (Action<PB>)L6),
      Tuple.Create("T1_焊枪", 6, 2700.0, SILVER, (Action<PB>)T1),
    };
    var work = new List<Tuple<string, int, double, double[], Action<PB>>> {
      Tuple.Create("W1_工作台", -1, 7850.0, BASEC, (Action<PB>)W1),
      Tuple.Create("W2_工件", -1, 7850.0, new[] { 0.60, 0.61, 0.63 }, (Action<PB>)W2),
      Tuple.Create("W3_焊缝", -1, 7850.0, new[] { 0.55, 0.38, 0.20 }, (Action<PB>)W3),
    };
    string only = args.Length > 0 ? args[0] : null;   // 调试：只建某一个零件
    var js = new StringBuilder("[\n"); var paths = new Dictionary<string, string>(); var links = new Dictionary<string, int>();
    if (only != null) {               // 调试：建指定零件（逗号分隔），各出一张等轴测图，不写质量属性文件
      var dbg = new StringBuilder(); var want = new HashSet<string>(only.Split(','));
      foreach (var s in spec.Concat(work)) {
        if (!want.Contains(s.Item1)) continue;
        var p = new PB(sw, tplP, s.Item1, s.Item2, s.Item3, s.Item4); s.Item5(p); p.m.EditRebuild3();
        Render(p.m, Path.Combine(dir, "render", "_调试_" + s.Item1 + ".png"), (int)swStandardViews_e.swIsometricView, false);
        Save(p, dbg);
      }
      Console.WriteLine("done (debug)"); return;
    }
    foreach (var s in spec) {
      var p = new PB(sw, tplP, s.Item1, s.Item2, s.Item3, s.Item4); s.Item5(p);
      paths[s.Item1] = Save(p, js); links[s.Item1] = s.Item2;
    }
    File.WriteAllText(Path.Combine(dir, "mass_properties.json"), js.ToString().TrimEnd('\n').TrimEnd(',') + "\n]\n", new UTF8Encoding(false));
    var wk = new StringBuilder();
    foreach (var s in work) { var p = new PB(sw, tplP, s.Item1, s.Item2, s.Item3, s.Item4); s.Item5(p); paths[s.Item1] = Save(p, wk); links[s.Item1] = -1; }

    for (int pose = 0; pose < 2; pose++) {
      ModelDoc2 am = (ModelDoc2)sw.NewDocument(tplA, 0, 0, 0); AssemblyDoc ad = (AssemblyDoc)am;
      double[] q = new double[6];
      if (pose == 1) { string[] tok = File.ReadAllText(Path.Combine(dir, "pose_weld.txt")).Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries); for (int i = 0; i < 6; i++) q[i] = double.Parse(tok[i], ci); }
      var F0 = Frames(new double[6]); var Fq = Frames(q);
      foreach (var kv in paths) {
        if (pose == 0 && links[kv.Key] < 0) continue;
        int oe = 0, ow = 0;
        sw.OpenDoc6(kv.Value, (int)swDocumentTypes_e.swDocPART, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref oe, ref ow);
        sw.ActivateDoc3(am.GetTitle(), false, 0, ref oe);
        Component2 cp = (Component2)ad.AddComponent5(kv.Value, 0, "", false, "", 0, 0, 0);
        if (cp == null) { Console.WriteLine("AddComponent failed: " + kv.Key); continue; }
        int lk = Math.Max(links[kv.Key], 0);
        Place(cp, Mul(Fq[lk], Inv(F0[lk])));
      }
      am.EditRebuild3();
      string nm = pose == 0 ? "机器人_零位" : "机器人_焊接位姿";
      int e = 0, w = 0; am.Extension.SaveAs(Path.Combine(dir, nm + ".SLDASM"), 0, 1, null, ref e, ref w);
      Render(am, Path.Combine(dir, "render", nm + "_等轴测.png"), (int)swStandardViews_e.swIsometricView, false);
      Render(am, Path.Combine(dir, "render", nm + "_正视.png"), (int)swStandardViews_e.swFrontView, true);
      Render(am, Path.Combine(dir, "render", nm + "_三轴测.png"), (int)swStandardViews_e.swTrimetricView, false);
      Render(am, Path.Combine(dir, "render", nm + "_二轴测.png"), (int)swStandardViews_e.swDimetricView, false);
      if (pose == 1) sw.CloseDoc(am.GetTitle());
    }
    if (only != null) { Console.WriteLine("done (debug)"); return; }
    Console.WriteLine("done");
  }
}
