#!/usr/bin/env python3
"""High-performance 1080p60 broadcast compositor & FFmpeg encoder for MotrixSim SLAM."""

from __future__ import annotations

import json
import math
import shutil
import struct
import subprocess
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SLM2_MAGIC = 0x324D4C53

_FONT_BOLD_CANDIDATES = (
    "/usr/share/fonts/noto/NotoSans-Bold.ttf",
    "/usr/share/fonts/noto/NotoSans-Medium.ttf",
    "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf",
)
_FONT_REG_CANDIDATES = (
    "/usr/share/fonts/noto/NotoSans-Medium.ttf",
    "/usr/share/fonts/noto/NotoSans-Regular.ttf",
    "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/TTF/DejaVuSans.ttf",
)
_FONT_MONO_CANDIDATES = (
    "/usr/share/fonts/TTF/JetBrainsMonoNerdFont-Bold.ttf",
    "/usr/share/fonts/noto/NotoSansMono-Medium.ttf",
    "/usr/share/fonts/noto/NotoSansMono-Regular.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
    "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
)


def _load_font(candidates: tuple[str, ...], size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for p in candidates:
        if Path(p).is_file():
            try:
                return ImageFont.truetype(p, size)
            except OSError:
                continue
    return ImageFont.load_default()


def probe_nvenc_available() -> bool:
    """Return True if ffmpeg can initialize h264_nvenc on this host."""
    if not shutil.which("ffmpeg"):
        return False
    try:
        r = subprocess.run(
            [
                "ffmpeg", "-y", "-v", "error",
                "-f", "lavfi", "-i", "color=c=black:s=256x256:r=60:d=0.05",
                "-c:v", "h264_nvenc", "-preset", "p4", "-pix_fmt", "yuv420p",
                "-f", "null", "-",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=10,
        )
        return r.returncode == 0
    except Exception:
        return False


def open_broadcast_ffmpeg(
    out_mp4: Path,
    width: int,
    height: int,
    fps: float,
    encoder: str = "auto",
    qp: int = 18,
    crf: int = 16,
    pix_fmt_in: str = "rgba",
) -> tuple[subprocess.Popen, str]:
    """Launch ffmpeg writing universal broadcast-grade H.264 MP4 (yuv420p + bt709 + faststart)."""
    out_mp4 = Path(out_mp4)
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    use_nvenc = (encoder == "nvenc") or (encoder == "auto" and probe_nvenc_available())

    vf = "scale=in_color_matrix=bt709:out_color_matrix=bt709:out_range=tv,format=yuv420p"
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-pix_fmt", pix_fmt_in,
        "-s", f"{int(width)}x{int(height)}",
        "-r", f"{float(fps):.6g}",
        "-i", "pipe:0",
        "-vf", vf,
        "-an",
    ]
    if use_nvenc:
        cmd += [
            "-c:v", "h264_nvenc",
            "-preset", "p7", "-tune", "hq",
            "-rc", "constqp", "-qp", str(int(qp)),
            "-b_ref_mode", "middle",
            "-spatial-aq", "1", "-temporal-aq", "1",
            "-color_range", "tv", "-colorspace", "bt709",
            "-color_primaries", "bt709", "-color_trc", "bt709",
            "-movflags", "+faststart",
            str(out_mp4),
        ]
        enc_name = f"h264_nvenc (p7 hq qp={qp})"
    else:
        cmd += [
            "-c:v", "libx264",
            "-preset", "medium", "-crf", str(int(crf)),
            "-pix_fmt", "yuv420p",
            "-color_range", "tv", "-colorspace", "bt709",
            "-color_primaries", "bt709", "-color_trc", "bt709",
            "-movflags", "+faststart",
            str(out_mp4),
        ]
        enc_name = f"libx264 (medium crf={crf})"

    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, bufsize=max(1, int(width) * int(height) * 4 * 2))
    return proc, enc_name


def _alpha_blend_roi(dst_rgba: np.ndarray, overlay_rgba: np.ndarray, x0: int, y0: int) -> None:
    """Fast in-place alpha blend of an RGBA overlay onto dst_rgba at (x0, y0)."""
    oh, ow = overlay_rgba.shape[:2]
    dh, dw = dst_rgba.shape[:2]
    if x0 >= dw or y0 >= dh or x0 + ow <= 0 or y0 + oh <= 0:
        return
    sx0 = max(0, -x0)
    sy0 = max(0, -y0)
    dx0 = max(0, x0)
    dy0 = max(0, y0)
    cw = min(ow - sx0, dw - dx0)
    ch = min(oh - sy0, dh - dy0)
    if cw <= 0 or ch <= 0:
        return

    src = overlay_rgba[sy0:sy0 + ch, sx0:sx0 + cw]
    roi = dst_rgba[dy0:dy0 + ch, dx0:dx0 + cw]
    alpha = src[..., 3:4].astype(np.uint16)
    inv_a = 255 - alpha
    roi[..., :3] = (
        (roi[..., :3].astype(np.uint16) * inv_a + src[..., :3].astype(np.uint16) * alpha + 127) // 255
    ).astype(np.uint8)
    roi[..., 3] = 255


class SlamOverlayRenderer:
    """Renders crisp isotropic 2D/3D Robust-SLAM map cards and composites onto 1080p frames."""

    def __init__(
        self,
        out_dir: Path,
        out_width: int = 1920,
        out_height: int = 1080,
        layout: str = "pip",
        scene_title: str = "Office Digital Twin",
        split_sim_width: int = 1180,
    ) -> None:
        self.out_dir = Path(out_dir)
        self.out_w = int(out_width)
        self.out_h = int(out_height)
        self.layout = layout
        self.scene_title = scene_title
        self.split_sim_w = int(split_sim_width)
        self.cloud_path = self.out_dir / "live_cloud.bin"
        self.live_status_path = self.out_dir / "live_status.json"

        self._f_title = _load_font(_FONT_BOLD_CANDIDATES, 16)
        self._f_sub = _load_font(_FONT_REG_CANDIDATES, 13)
        self._f_mono = _load_font(_FONT_MONO_CANDIDATES, 14)
        self._f_pill = _load_font(_FONT_MONO_CANDIDATES, 15)

        if self.layout == "pip":
            self.card_w = max(360, int(round(self.out_w * 0.295)))  # ~566 on 1080p
            self.card_h = max(300, int(round(self.out_h * 0.41)))   # ~443 on 1080p
            self.card_x = self.out_w - self.card_w - 28
            self.card_y = 24
        elif self.layout == "split":
            self.card_w = self.out_w - self.split_sim_w
            self.card_h = self.out_h
            self.card_x = self.split_sim_w
            self.card_y = 0
        else:
            self.card_w = 480
            self.card_h = 380
            self.card_x = 0
            self.card_y = 0

        self._canvas = np.empty((self.out_h, self.out_w, 4), dtype=np.uint8)
        self._canvas[..., 3] = 255

        self._last_cloud_mtime = -1
        self._last_status_mtime = -1
        self._last_card_status_mtime = -1
        self._cached_slam_card: np.ndarray | None = None
        self._cached_status: dict[str, Any] = {}
        self._cached_pill_key: str = ""
        self._cached_pill: np.ndarray | None = None
        self._smooth_bounds: np.ndarray | None = None

    def _read_live_status(self) -> dict[str, Any]:
        try:
            st = self.live_status_path.stat()
            if st.st_mtime_ns != self._last_status_mtime:
                self._cached_status = json.loads(self.live_status_path.read_text(encoding="utf-8"))
                self._last_status_mtime = st.st_mtime_ns
        except Exception:
            pass
        return self._cached_status

    def render_slam_card(self, width: int | None = None, height: int | None = None, force: bool = False) -> np.ndarray:
        """Render or return cached RGBA SLAM map card."""
        cw = int(width or self.card_w)
        ch = int(height or self.card_h)
        st_data = self._read_live_status()

        cloud_mtime = -1
        try:
            cloud_mtime = self.cloud_path.stat().st_mtime_ns
        except OSError:
            pass

        if (
            not force
            and self._cached_slam_card is not None
            and self._cached_slam_card.shape[0] == ch
            and self._cached_slam_card.shape[1] == cw
            and cloud_mtime == self._last_cloud_mtime
            and self._last_status_mtime == self._last_card_status_mtime
        ):
            return self._cached_slam_card

        pts = None
        traj = None
        if cloud_mtime != -1:
            try:
                blob = self.cloud_path.read_bytes()
                if len(blob) >= 16:
                    magic, _rev, n_pts, n_traj = struct.unpack_from("<4I", blob, 0)
                    need = 16 + (n_pts + n_traj) * 16
                    if magic == SLM2_MAGIC and len(blob) >= need and n_pts > 0:
                        pts = np.frombuffer(blob, dtype=np.float32, count=n_pts * 4, offset=16).reshape(-1, 4)
                        if n_traj > 0:
                            traj = np.frombuffer(
                                blob, dtype=np.float32, count=n_traj * 4, offset=16 + n_pts * 16
                            ).reshape(-1, 4)
                        self._last_cloud_mtime = cloud_mtime
            except OSError:
                pass

        is_pip = self.layout == "pip"
        bg_alpha = 224 if is_pip else 255
        radius = 16 if is_pip else 0

        card = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        dr = ImageDraw.Draw(card)
        if radius > 0:
            dr.rounded_rectangle(
                [0, 0, cw - 1, ch - 1],
                radius=radius,
                fill=(9, 15, 28, bg_alpha),
                outline=(56, 189, 248, 125),
                width=2,
            )
        else:
            dr.rectangle([0, 0, cw - 1, ch - 1], fill=(9, 15, 28, 255))
            dr.line([(0, 0), (0, ch)], fill=(45, 65, 96, 255), width=2)

        hdr_h = 40
        ftr_h = 40
        pad = 14

        dr.line([(pad, hdr_h), (cw - pad, hdr_h)], fill=(38, 56, 84, 200), width=1)
        dr.ellipse([pad, 14, pad + 10, 24], fill=(16, 185, 129, 255))
        dr.text((pad + 18, 10), "ROBUST-SLAM LIO  |  LIVE MAP", font=self._f_title, fill=(226, 238, 252, 255))
        n_pts_show = int(st_data.get("points_accumulated") or (len(pts) if pts is not None else 0))
        pts_lbl = f"{n_pts_show / 1000.0:.1f}k pts" if n_pts_show >= 1000 else f"{n_pts_show} pts"
        tb = dr.textbbox((0, 0), pts_lbl, font=self._f_mono)
        dr.text((cw - pad - (tb[2] - tb[0]), 12), pts_lbl, font=self._f_mono, fill=(125, 211, 252, 230))

        vx0, vy0 = pad, hdr_h + 10
        vw, vh = cw - 2 * pad, ch - hdr_h - ftr_h - 20

        grid_col = (24, 38, 60, 140)
        for gx in range(vx0 + vw // 6, vx0 + vw, max(40, vw // 6)):
            dr.line([(gx, vy0), (gx, vy0 + vh)], fill=grid_col, width=1)
        for gy in range(vy0 + vh // 5, vy0 + vh, max(40, vh // 5)):
            dr.line([(vx0, gy), (vx0 + vw, gy)], fill=grid_col, width=1)

        card_np = np.array(card, dtype=np.uint8)

        if pts is not None and len(pts) > 0:
            labels = pts[:, 3].astype(np.int32)
            # Strict architectural wall filter: drop ceiling (2) and low-Z grazing floor noise (<0.22 m)
            m_wall_all = (labels == 1) & (pts[:, 2] >= 0.22) & (pts[:, 2] <= 2.60)
            m_gnd_all = (labels == 0) & (pts[:, 2] >= -0.18) & (pts[:, 2] <= 0.16)

            wall_pts = pts[m_wall_all]
            gnd_pts = pts[m_gnd_all]
            if len(wall_pts) > 160000:
                wall_pts = wall_pts[::max(1, len(wall_pts) // 160000)]
            if len(gnd_pts) > 70000:
                gnd_pts = gnd_pts[::max(1, len(gnd_pts) // 70000)]

            # Compute crisp 1:1 bounding box strictly from real wall structures + trajectory (never outer floor halos)
            ref_xy = wall_pts[:, :2] if len(wall_pts) >= 50 else pts[labels != 2, :2]
            if len(ref_xy) == 0:
                ref_xy = pts[:, :2]
            lo = np.percentile(ref_xy, 0.4, axis=0)
            hi = np.percentile(ref_xy, 99.6, axis=0)
            if traj is not None and len(traj) > 0:
                lo = np.minimum(lo, traj[:, :2].min(axis=0) - 1.5)
                hi = np.maximum(hi, traj[:, :2].max(axis=0) + 1.5)
            margin = np.maximum(1.2, 0.05 * (hi - lo))
            target_b = np.array(
                [lo[0] - margin[0], hi[0] + margin[0], lo[1] - margin[1], hi[1] + margin[1]],
                dtype=np.float64,
            )
            cx = 0.5 * (target_b[0] + target_b[1])
            cy = 0.5 * (target_b[2] + target_b[3])
            half_w = max(5.5, 0.5 * (target_b[1] - target_b[0]))
            half_h = max(5.5, 0.5 * (target_b[3] - target_b[2]))
            target_b = np.array([cx - half_w, cx + half_w, cy - half_h, cy + half_h], dtype=np.float64)

            if self._smooth_bounds is None:
                self._smooth_bounds = target_b
            else:
                sb = self._smooth_bounds
                sb[0] = min(target_b[0], sb[0] * 0.92 + target_b[0] * 0.08)
                sb[1] = max(target_b[1], sb[1] * 0.92 + target_b[1] * 0.08)
                sb[2] = min(target_b[2], sb[2] * 0.92 + target_b[2] * 0.08)
                sb[3] = max(target_b[3], sb[3] * 0.92 + target_b[3] * 0.08)

            xmin, xmax, ymin, ymax = self._smooth_bounds
            span_x = max(1e-3, xmax - xmin)
            span_y = max(1e-3, ymax - ymin)
            scale = min((vw - 10) / span_x, (vh - 10) / span_y)
            ox = vx0 + 0.5 * vw - 0.5 * (xmin + xmax) * scale
            oy = vy0 + 0.5 * vh + 0.5 * (ymin + ymax) * scale

            def _to_px(wx: np.ndarray, wy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
                px_ = np.rint(ox + wx * scale).astype(np.int32)
                py_ = np.rint(oy - wy * scale).astype(np.int32)
                return px_, py_

            # Layer 1: ultra-subtle interior-only floor shading (clipped near traversed corridor, zero outer ring halo)
            if len(gnd_pts) > 0:
                gxy = gnd_pts[:, :2]
                if traj is not None and len(traj) > 0:
                    # Fast grid-proximity filter (~2.5 m around trajectory) without heavy KDTree rebuild
                    t_sub = traj[::max(1, len(traj) // 160), :2]
                    d2_min = np.full(len(gxy), 1e9, dtype=np.float32)
                    for k0 in range(0, len(t_sub), 32):
                        blk = t_sub[k0:k0 + 32]
                        dx_ = gxy[:, None, 0] - blk[None, :, 0]
                        dy_ = gxy[:, None, 1] - blk[None, :, 1]
                        d2_min = np.minimum(d2_min, (dx_ * dx_ + dy_ * dy_).min(axis=1))
                    gxy = gxy[d2_min <= 6.76]  # 2.6 m radius
                if len(gxy) > 0:
                    gx_p, gy_p = _to_px(gxy[:, 0], gxy[:, 1])
                    inbg = (gx_p >= vx0) & (gx_p < vx0 + vw) & (gy_p >= vy0) & (gy_p < vy0 + vh)
                    card_np[gy_p[inbg], gx_p[inbg]] = (20, 36, 56, 232)

            # Layer 2: razor-sharp 1px vertical-density-accumulated architectural walls (like real Mid-360 / CloudCompare)
            if len(wall_pts) > 0:
                wx_p, wy_p = _to_px(wall_pts[:, 0], wall_pts[:, 1])
                inbw = (wx_p >= vx0) & (wx_p < vx0 + vw) & (wy_p >= vy0) & (wy_p < vy0 + vh)
                if np.any(inbw):
                    wx_v = wx_p[inbw]
                    wy_v = wy_p[inbw]
                    wz_v = wall_pts[inbw, 2]
                    cnt = np.zeros((ch, cw), dtype=np.int32)
                    zmax = np.zeros((ch, cw), dtype=np.float32)
                    np.add.at(cnt, (wy_v, wx_v), 1)
                    np.maximum.at(zmax, (wy_v, wx_v), wz_v)
                    # Require >= 2 stacked vertical hits once map matures (suppresses isolated single-hit speckle)
                    min_hits = 2 if len(wall_pts) >= 4000 else 1
                    hit = cnt >= min_hits
                    if np.any(hit):
                        inten = np.clip(np.log1p(cnt[hit]) / np.log1p(16.0), 0.35, 1.0)
                        zn = np.clip((zmax[hit] - 0.25) / 2.05, 0.0, 1.0)
                        r_c = np.clip((55.0 + 185.0 * zn) * inten, 0, 255).astype(np.uint8)
                        g_c = np.clip((198.0 + 54.0 * zn) * inten, 0, 255).astype(np.uint8)
                        b_c = np.clip((242.0 + 13.0 * zn) * inten, 0, 255).astype(np.uint8)
                        card_np[hit] = np.stack([r_c, g_c, b_c, np.full_like(r_c, 255)], axis=-1)

            card = Image.fromarray(card_np, mode="RGBA")
            dr = ImageDraw.Draw(card)

            if traj is not None and len(traj) >= 2:
                tx, ty = _to_px(traj[:, 0], traj[:, 1])
                pts_line = list(zip(tx.tolist(), ty.tolist()))
                dr.line(pts_line, fill=(251, 146, 60, 240), width=2)
                sx0, sy0 = int(tx[0]), int(ty[0])
                dr.ellipse(
                    [sx0 - 4, sy0 - 4, sx0 + 4, sy0 + 4],
                    fill=(56, 189, 248, 255),
                    outline=(255, 255, 255, 255),
                    width=1,
                )
                rx0, ry0 = int(tx[-1]), int(ty[-1])
                ryaw = float(traj[-1, 3])
                hx = rx0 + int(round(math.cos(ryaw) * 13))
                hy = ry0 - int(round(math.sin(ryaw) * 13))
                dr.line([(rx0, ry0), (hx, hy)], fill=(52, 211, 153, 255), width=2)
                dr.ellipse(
                    [rx0 - 5, ry0 - 5, rx0 + 5, ry0 + 5],
                    fill=(16, 185, 129, 255),
                    outline=(255, 255, 255, 255),
                    width=2,
                )
        else:
            msg = "Initializing Robust-SLAM LIO..."
            tb = dr.textbbox((0, 0), msg, font=self._f_sub)
            dr.text(
                (vx0 + (vw - (tb[2] - tb[0])) // 2, vy0 + vh // 2 - 8),
                msg,
                font=self._f_sub,
                fill=(148, 163, 184, 220),
            )

        fy = ch - ftr_h
        dr.line([(pad, fy), (cw - pad, fy)], fill=(38, 56, 84, 200), width=1)
        kf = int(st_data.get("keyframes") or 0)
        loops = int(st_data.get("loops") or 0)
        path_m = float(st_data.get("path_m") or 0.0)
        ate_m = float(st_data.get("gt_ate_rmse_m") or -1.0)
        ate_str = f"ATE {ate_m * 100.0:.1f}cm" if ate_m >= 0 else "ATE --"
        footer = f"KF {kf}  |  LOOPS {loops}  |  {path_m:.1f}m  |  {ate_str}"
        dr.text((pad, fy + 11), footer, font=self._f_mono, fill=(186, 230, 253, 240))

        self._last_card_status_mtime = self._last_status_mtime
        self._cached_slam_card = np.array(card, dtype=np.uint8)
        return self._cached_slam_card

    def _render_pill(self, text: str) -> np.ndarray:
        if text == self._cached_pill_key and self._cached_pill is not None:
            return self._cached_pill
        tmp = Image.new("RGBA", (10, 10), (0, 0, 0, 0))
        dr = ImageDraw.Draw(tmp)
        bb = dr.textbbox((0, 0), text, font=self._f_pill)
        tw, th = bb[2] - bb[0], bb[3] - bb[1]
        pw, ph = tw + 34, th + 20
        pill = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        pdr = ImageDraw.Draw(pill)
        pdr.rounded_rectangle(
            [0, 0, pw - 1, ph - 1],
            radius=12,
            fill=(9, 15, 28, 212),
            outline=(56, 189, 248, 115),
            width=1,
        )
        pdr.text((17, (ph - th) // 2 - 2), text, font=self._f_pill, fill=(226, 238, 252, 250))
        self._cached_pill_key = text
        self._cached_pill = np.array(pill, dtype=np.uint8)
        return self._cached_pill

    def composite(
        self,
        sim_rgba: np.ndarray,
        sim_t: float,
        phase_label: str,
        fps_label: str = "1080p 60Hz",
    ) -> np.ndarray:
        """Composite a raw MotrixSim RGBA frame into the output 1080p RGBA frame."""
        if self.layout == "clean":
            if sim_rgba.shape[0] == self.out_h and sim_rgba.shape[1] == self.out_w:
                return np.ascontiguousarray(sim_rgba)
            im = Image.fromarray(sim_rgba, mode="RGBA").resize((self.out_w, self.out_h), Image.Resampling.BILINEAR)
            return np.asarray(im, dtype=np.uint8)

        if self.layout == "split":
            sh, sw = sim_rgba.shape[:2]
            if sw == self.split_sim_w and sh == self.out_h:
                self._canvas[:, :self.split_sim_w, :] = sim_rgba
            else:
                im = Image.fromarray(sim_rgba, mode="RGBA").resize(
                    (self.split_sim_w, self.out_h), Image.Resampling.BILINEAR
                )
                self._canvas[:, :self.split_sim_w, :] = np.asarray(im, dtype=np.uint8)
            slam_card = self.render_slam_card(self.out_w - self.split_sim_w, self.out_h)
            self._canvas[:, self.split_sim_w:, :] = slam_card
            pill_txt = f"MotrixSim 1.0  |  {self.scene_title}  |  t={sim_t:5.1f}s  |  {phase_label}  |  {fps_label}"
            pill = self._render_pill(pill_txt)
            _alpha_blend_roi(self._canvas, pill, 24, self.out_h - pill.shape[0] - 22)
            return self._canvas

        # Default: "pip"
        if sim_rgba.shape[0] == self.out_h and sim_rgba.shape[1] == self.out_w:
            np.copyto(self._canvas, sim_rgba)
        else:
            im = Image.fromarray(sim_rgba, mode="RGBA").resize((self.out_w, self.out_h), Image.Resampling.BILINEAR)
            np.copyto(self._canvas, np.asarray(im, dtype=np.uint8))

        slam_card = self.render_slam_card(self.card_w, self.card_h)
        _alpha_blend_roi(self._canvas, slam_card, self.card_x, self.card_y)

        pill_txt = f"MotrixSim 1.0  |  {self.scene_title}  |  t={sim_t:5.1f}s  |  {phase_label}  |  {fps_label}"
        pill = self._render_pill(pill_txt)
        _alpha_blend_roi(self._canvas, pill, 28, self.out_h - pill.shape[0] - 24)
        return self._canvas
