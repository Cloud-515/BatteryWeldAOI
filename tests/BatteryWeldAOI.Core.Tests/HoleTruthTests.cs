using BatteryWeldAOI.Core.Models;
using BatteryWeldAOI.Core.Vision;
using OpenCvSharp;
using Xunit;
using Xunit.Abstractions;

namespace BatteryWeldAOI.Core.Tests;

/// <summary>
/// 孔位（极柱）识别的**绝对真值**回归：用用户手绘标注反解出的孔位坐标钉住算法输出。
///
/// 为什么需要这组用例（2026-09-18）：「焊环与孔洞几乎连在一起」的极端工况下，
/// `HoleLocator` 的三材质分层会整体塌掉（端面金属被反光冲白 → 第一次 Otsu 把孔位端面划进暗层，
/// 中间层只剩 3~5% 的过渡带 → 没有面积 ≥60px 的连通域），算法于是**无条件**退到
/// "以焊环圆心为原点"的梯度卡尺；卡尺在这一步会把"半圈孔沿 + 半圈熔核内沿"平均成一个
/// *自洽但无意义*的圆。实测后果：
///   · Img000（19-22-06）：孔心偏 6.21mm、偏移量报 1.761mm 而真值 ≈4.45mm（**偏低 2.5 倍**），
///     界面仍判 OK —— 属"该判 NG 却判合格"的方向；
///   · Img009（16-49-03）：孔位半径量成真值的 1.71 倍 → 被 `MaxPinRadiusRatio` 拦下报"异常"，
///     而真值 2.00mm 本来完全可测。
///
/// 真值来源：用户手绘圈按颜色分离，再用**算法自己画的红圈（焊环）/绿圈（极柱）**反解
/// "原图坐标 → 截图坐标"的等比+平移映射（映射校验：红圈 91.11/90.14、绿圈 32.09/31.80，
/// 误差 &lt;1.2%）。详见 `REPORT_hole_near_ring.md` 与 `.scratch/case000/userblue2.py`。
///
/// 本组用例刻意用**绝对真值 + 逐帧断言**，而不是此仓库既有 pp 用例的"中位数落在某带内"——
/// 那条口径对"7.7% 的帧走错路径"没有鉴别力（错误帧动不了中位数，实测 median pin/ring 0.226
/// 始终稳稳在带内）。
/// </summary>
public class HoleTruthTests
{
    private const string Root = "pp";
    private readonly ITestOutputHelper _output;
    private readonly InspectionConfig _config = new();
    private readonly WeldInspectionAlgorithm _algorithm;

    // 用户手绘标注反解出的**原图像素**真值（孔位圆心与半径）
    private static readonly Dictionary<string, (double X, double Y, double R)> Truth = new()
    {
        ["19-22-06"] = (2389.4, 1791.7, 143.3),   // Img000：卡尺兜底静默错读数那一帧
        ["16-49-03"] = (2739.9, 1917.9, 113.6),   // Img009：假"孔洞半径异常"那一帧
    };

    public HoleTruthTests(ITestOutputHelper output)
    {
        _output = output;
        _algorithm = new WeldInspectionAlgorithm(_config, NinePointCalibration.PureScale(_config.MmPerPixel));
    }

    /// <summary>
    /// 两帧都必须**测得出**，且孔位与真值的圆心差 ≤60px（1.4mm）、半径比落在 0.85~1.25。
    ///
    /// 三条阈值都是"刚好卡在实测值之外"：改动后实测 Img000 圆心差 19.7px、半径比 0.98；
    /// Img009 圆心差 58px、半径比 1.11。60px 给 Img009 留的余量最小（约 3%），
    /// 若后续改动把它推过 60px，说明这条链路的精度又退化了——那时应该改代码，而不是放宽这里。
    /// </summary>
    [Fact]
    public void ExtremeFrames_HoleIsMeasuredAtUserAnnotatedTruth()
    {
        var checkedFrames = 0;
        foreach (var (tag, truth) in Truth)
        {
            var file = FindFrame(tag);
            if (file is null)
                continue;   // 样本集可能不随源码分发，与 RealSampleTests 同口径
            checkedFrames++;

            using var image = Cv2.ImRead(file, ImreadModes.Color);
            Assert.False(image.Empty(), $"{tag}: 读取失败");
            var result = _algorithm.Inspect(image, new WeldPoint { Index = 0, Name = tag });

            Assert.False(result.HasError, $"{tag}: 不该测不出来 —— {result.ErrorMessage}");
            Assert.True(result.PoleRadiusPx > 0, $"{tag}: 未给出孔位半径");

            // 结果里的几何量在工作分辨率上，换算回原图再与真值比
            var scale = result.SourceSizePx.Width / (double)result.ProcessedSizePx.Width;
            var cx = result.PoleCenterPx.X * scale;
            var cy = result.PoleCenterPx.Y * scale;
            var r = result.PoleRadiusPx * scale;
            var centerError = Math.Sqrt((cx - truth.X) * (cx - truth.X) + (cy - truth.Y) * (cy - truth.Y));

            _output.WriteLine($"{tag}: 孔心 ({cx:F0},{cy:F0}) r={r:F0} | 真值 ({truth.X:F0},{truth.Y:F0}) " +
                              $"r={truth.R:F0} | 圆心差 {centerError:F1}px 半径比 {r / truth.R:F3} | D={result.OffsetDistanceMm:F3}mm");

            Assert.True(centerError <= 60, $"{tag}: 孔心离真值 {centerError:F1}px（上限 60px）");
            Assert.InRange(r / truth.R, 0.85, 1.25);
        }

        Assert.True(checkedFrames > 0, "未找到任何真值帧（样本集缺失）");
    }

    /// <summary>
    /// Img000 的偏移量必须落在真值附近（4.45mm ±1.0mm），**不允许再被压低到 2mm 以下**。
    ///
    /// 这一条是本类错误的核心危害：孔位错 → 偏移量系统性偏小 → 该判 NG 的帧报 OK。
    /// 阈值取 ±1.0mm：真值本身有区间（用算法自己报的焊环心算 4.45mm、用用户手绘焊环心算 5.74mm、
    /// 用凹陷圆环机械基准算 4.13mm），并且 60px 的孔位容差折算到毫米约 1.4mm。
    /// </summary>
    [Fact]
    public void ExtremeFrame_OffsetIsNotUnderReported()
    {
        var file = FindFrame("19-22-06");
        if (file is null)
            return;

        using var image = Cv2.ImRead(file, ImreadModes.Color);
        var result = _algorithm.Inspect(image, new WeldPoint { Index = 0, Name = "19-22-06" });

        Assert.True(result.HasValidOffset, $"偏移量无效：{result.ErrorMessage}");
        _output.WriteLine($"Img000 偏移量 = {result.OffsetDistanceMm:F3}mm（真值 ≈4.45mm，改动前为 1.761mm）");
        Assert.InRange(result.OffsetDistanceMm, 3.4, 5.5);
    }

    /// <summary>
    /// 孔位不得来自"卡尺兜底"：分层路径必须能在这两帧上给出结果。
    ///
    /// 这条是**机理守卫**——上面两条只钉结果，而结果可能被别的口径巧合修好。
    /// 判据：孔/环比 ≤0.40 且孔位半径与原图像的 5mm 孔（卡尺实测直径 5mm → 半径 106.6 原始像素）
    /// 相差不超过 1.35 倍。卡尺兜底在这两帧上给的是 170.3 / 195.1 原始像素（1.60 / 1.83 倍）。
    /// </summary>
    [Fact]
    public void ExtremeFrames_HoleDiameterMatchesCalibratedFiveMillimetreBore()
    {
        // 用户带卡尺到现场实测：孔直径 5mm；像素当量 0.0235 mm/原图像素（见 InspectionConfig.MmPerPixel）
        const double expectedRadiusPx = 2.5 / 0.0235;   // ≈106.4
        var checkedFrames = 0;
        foreach (var tag in Truth.Keys)
        {
            var file = FindFrame(tag);
            if (file is null)
                continue;
            checkedFrames++;

            using var image = Cv2.ImRead(file, ImreadModes.Color);
            var result = _algorithm.Inspect(image, new WeldPoint { Index = 0, Name = tag });
            Assert.True(result.PoleRadiusPx > 0, $"{tag}: 未给出孔位半径");

            var scale = result.SourceSizePx.Width / (double)result.ProcessedSizePx.Width;
            var radiusPx = result.PoleRadiusPx * scale;
            _output.WriteLine($"{tag}: 孔位半径 {radiusPx:F0} 原始像素（卡尺实测 5mm 孔 → {expectedRadiusPx:F0}px，" +
                              $"比值 {radiusPx / expectedRadiusPx:F2}）");
            Assert.InRange(radiusPx / expectedRadiusPx, 0.75, 1.35);
        }
        Assert.True(checkedFrames > 0, "未找到任何真值帧（样本集缺失）");
    }

    /// <summary>
    /// `10-15-33 999 / OK_441`（2025-09-12，SN …0041）：三类 Otsu 中间层覆盖了整个孔位端面
    /// （种子 r=15.32 工作px），外径弧拟合 r=15.20（0.992×种子），被旧判据"弧必须 ≥1.05×种子"
    /// 误杀 → HoleLocator 返回 null → 退回卡尺后逐射线残差 16.4%×半径（上限 10%）→
    /// 旧行为报"孔位不可信"。
    ///
    /// 改为下界自洽判据（<see cref="InspectionConfig.HoleOuterArcMinRadiusRatioOfSeed"/>）后
    /// 必须走分层外径弧测出正确孔位：原图约 (2613,1933) r≈121，与独立目视/Hough 真值
    /// ≈(2616,1940) r≈115 吻合；焊环必须经 |∇I| 边缘精修（原图 r≈493，厂商圆 488.4），
    /// 不再是粗检填洞掩码的 r=534（偏大 ~9%）。样本缺失时跳过。
    /// </summary>
    [Fact]
    public void ThreeClassFullFaceSeed_OuterArcAccepted_AndRingIsEdgeRefined()
    {
        var file = FindFrameAnyDate("10-15-33 999");
        if (file is null)
        {
            _output.WriteLine("未找到 tests/pp/2025-09-12 样本，跳过。");
            return;
        }

        using var image = Cv2.ImRead(file, ImreadModes.Color);
        Assert.False(image.Empty(), $"{Path.GetFileName(file)}: 读取失败");
        var result = _algorithm.Inspect(image, new WeldPoint { Index = 0, Name = "10-15-33 999" });

        var scale = result.SourceSizePx.Width / (double)Math.Max(1, result.ProcessedSizePx.Width);
        var cx = result.PoleCenterPx.X * scale;
        var cy = result.PoleCenterPx.Y * scale;
        var pinR = result.PoleRadiusPx * scale;
        var ringCx = result.WeldCenterSourcePx.X;
        var ringCy = result.WeldCenterSourcePx.Y;
        var ringR = result.WeldRadiusSourcePx;
        var innerR = result.WeldInnerRadiusPx * scale;
        _output.WriteLine($"判定={result.DefectTextZh} 异常={result.HasError} D={result.OffsetDistanceMm:F3}mm；" +
                          $"孔心=({cx:F1},{cy:F1}) r={pinR:F1}；焊环心=({ringCx:F1},{ringCy:F1}) r={ringR:F1}；" +
                          $"内沿 r={innerR:F1}；依据={result.ErrorMessage}");

        Assert.False(result.HasError, $"不该再报'孔位不可信'：{result.ErrorMessage}");
        Assert.True(result.IsOk, $"应为良品：{result.DefectTextZh} {result.ErrorMessage}");

        // 孔位必须来自外径弧分层路径（真值≈(2616,1940) r≈115；外径弧实测 (2613,1933) r≈121）
        var pinError = Math.Sqrt((cx - 2616) * (cx - 2616) + (cy - 1940) * (cy - 1940));
        Assert.True(pinError <= 40, $"孔心离独立真值 {pinError:F1}px（上限 40）");
        Assert.InRange(pinR / 115.0, 0.85, 1.25);

        // 焊环必须是边缘精修后的圆（厂商圆 (2640.4,1966.8) r=488.4；粗检填洞圆是 r=534）
        Assert.InRange(ringR, 470, 515);
        var ringError = Math.Sqrt((ringCx - 2640.4) * (ringCx - 2640.4)
                                + (ringCy - 1966.8) * (ringCy - 1966.8));
        Assert.True(ringError <= 25, $"焊环圆心离厂商圆 {ringError:F1}px（上限 25）");
    }

    /// <summary>
    /// SN …0028 的两张"黑环/冲白"帧（2025-09-12，用户 2026-12-17/18 报）：
    ///   · `02-12-46 585 / OK_471`（Img000）：黑环与熔核外沿交叠/紧邻，旧 |∇I| 精修把黑环边当外沿
    ///     （r=512 偏大 ~24px、圆心偏 ~45px）；按 3×3 小窗纹理外沿（剔除黑环带）为
    ///     `(2545.3,1717.7) r≈488`（`FIXPLAN` 第 18 节）。内沿旧方法取不到（熔核环宽 --），
    ///     小窗纹理回退后必须取到内沿；
    ///   · `02-13-02 410 / OK_501`（Img010）：冲白把熔核环切成几段 → 掩码种子圆心偏 16 工作px，
    ///     孔位搜索圆错过了真实孔位 → 曾报"孔位不可信（残差 39.1%）"；
    ///     边缘自洽焊环回退 + 重试孔位后必须 OK：环 ≈(2601.6,1839.3) r≈483、
    ///     孔 ≈(2669,1798) r≈133（独立真值 (2672.2,1800.6) r≈129）、D≈1.86mm；
    ///     且内沿也必须取到。样本缺失时跳过。
    /// </summary>
    [Fact]
    public void BlackRingFrames_EdgeRingFallbackAndInnerEdge()
    {
        var frames = new (string Tag, double PinX, double PinY, double PinR,
            double RingX, double RingY, double RingR, double MaxD)[]
        {
            ("02-12-46 585", 2441.7, 1684.1, 128.1, 2545.3, 1717.7, 487.9, 6.6),
            ("02-13-02 410", 2672.2, 1800.6, 128.9, 2601.5, 1839.1, 483.0, 6.6),
            // 2026-12-18 用户报 Img012（#12，02-13-05 599 / OK_507）：旧 |∇I| 精修在本帧返回 null，
            // 红圈停留在粗检掩码圆 r=535.8；3×3 纹理外沿回退给 (2494.7,1908.9) r≈497.2（SN 族值 0.133）。
            ("02-13-05 599", 2580.1, 1848.6, 118.5, 2494.7, 1908.9, 497.2, 6.6),
        };
        var checkedFrames = 0;
        foreach (var (tag, pinX, pinY, pinR, ringX, ringY, ringR, maxD) in frames)
        {
            var file = FindFrameAnyDate(tag);
            if (file is null)
                continue;
            checkedFrames++;

            using var image = Cv2.ImRead(file, ImreadModes.Color);
            Assert.False(image.Empty(), $"{tag}: 读取失败");
            var result = _algorithm.Inspect(image, new WeldPoint { Index = 0, Name = tag });

            var scale = result.SourceSizePx.Width / (double)Math.Max(1, result.ProcessedSizePx.Width);
            var cx = result.PoleCenterPx.X * scale;
            var cy = result.PoleCenterPx.Y * scale;
            var pr = result.PoleRadiusPx * scale;
            var rcx = result.WeldCenterSourcePx.X;
            var rcy = result.WeldCenterSourcePx.Y;
            var rr = result.WeldRadiusSourcePx;
            var innerRx = result.WeldInnerRadiusSourcePx;
            _output.WriteLine($"{tag}: 判定={result.DefectTextZh} 异常={result.HasError} D={result.OffsetDistanceMm:F3}mm；" +
                              $"孔=({cx:F1},{cy:F1}) r={pr:F1}；环=({rcx:F1},{rcy:F1}) r={rr:F1}；" +
                              $"内沿 r={innerRx:F1}；依据={result.ErrorMessage}");

            Assert.False(result.HasError, $"{tag}: 不该报测量失败：{result.ErrorMessage}");
            Assert.True(result.IsOk, $"{tag}: 应为良品：{result.DefectTextZh}");
            Assert.True(result.HasValidOffset && result.OffsetDistanceMm < maxD);

            var pinError = Math.Sqrt((cx - pinX) * (cx - pinX) + (cy - pinY) * (cy - pinY));
            Assert.True(pinError <= 40, $"{tag}: 孔心离独立真值 {pinError:F1}px（上限 40）");
            Assert.InRange(pr / pinR, 0.85, 1.25);

            var ringError = Math.Sqrt((rcx - ringX) * (rcx - ringX) + (rcy - ringY) * (rcy - ringY));
            Assert.True(ringError <= 30, $"{tag}: 焊环心离真值 {ringError:F1}px（上限 30）");
            Assert.InRange(rr / ringR, 0.90, 1.12);

            // 内外沿：必须有内沿且比外半径小（旧口径下这两帧都是"本次未取到熔核内沿"）
            Assert.True(innerRx > 0, $"{tag}: 未取到熔核内沿（小窗纹理回退失效）");
            Assert.InRange(innerRx / rr, 0.15, 0.60);
        }
        Assert.True(checkedFrames > 0, "未找到 tests/pp/2025-09-12 SN…0028 样本，跳过。");
    }

    /// <summary>从测试输出目录向上找 `tests/pp/2025-09-11/Orignal_pic/*&#47;&lt;时间戳&gt;*.jpg`。</summary>
    private static string? FindFrame(string tag)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            var root = Path.Combine(dir.FullName, "tests", Root, "2025-09-11", "Orignal_pic");
            if (Directory.Exists(root))
            {
                var hit = Directory.EnumerateFiles(root, $"{tag}*.jpg", SearchOption.AllDirectories).FirstOrDefault();
                if (hit is not null)
                    return hit;
            }
            dir = dir.Parent;
        }
        return null;
    }

    /// <summary>在所有日期批次下找 `tests/pp/*/Orignal_pic/*&#47;&lt;时间戳&gt;*.jpg`。</summary>
    private static string? FindFrameAnyDate(string tag)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            var pp = Path.Combine(dir.FullName, "tests", Root);
            if (Directory.Exists(pp))
            {
                foreach (var batch in Directory.EnumerateDirectories(pp).OrderBy(d => d, StringComparer.Ordinal))
                {
                    var root = Path.Combine(batch, "Orignal_pic");
                    if (!Directory.Exists(root))
                        continue;
                    var hit = Directory.EnumerateFiles(root, $"{tag}*.jpg", SearchOption.AllDirectories)
                        .FirstOrDefault();
                    if (hit is not null)
                        return hit;
                }
            }
            dir = dir.Parent;
        }
        return null;
    }
}
