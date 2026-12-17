"""Structured JSON, Markdown, and HTML report generator for M5/M6 inspection missions."""
import json
from pathlib import Path
from typing import Tuple

from sky_sentinel_mission.core.inspection_models import InspectionMissionReport


class InspectionReportGenerator:
    """Writes consistent JSON, Markdown, and HTML inspection reports with full evidence traceability."""

    def generate(self, report: InspectionMissionReport, output_dir: Path) -> Tuple[Path, Path, Path]:
        output_dir.mkdir(parents=True, exist_ok=True)
        data = report.to_dict()

        json_path = output_dir / f'{report.mission_id}_inspection_report.json'
        md_path = output_dir / f'{report.mission_id}_inspection_report.md'
        html_path = output_dir / f'{report.mission_id}_inspection_report.html'

        json_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding='utf-8')
        md_path.write_text(self._render_markdown(data), encoding='utf-8')
        html_path.write_text(self._render_html(data), encoding='utf-8')
        return json_path, md_path, html_path

    @staticmethod
    def _render_markdown(data: dict) -> str:
        lines = [
            f"# SkySentinel 工业巡检报告 — `{data['mission_id']}`",
            '',
            '## 1. 任务总览',
            '',
            '| 指标 | 数值 |',
            '|---|---|',
            f"| 任务状态 | `{data['mission_state']}` |",
            f"| 巡检耗时 | {data['inspection_duration_sec']:.2f} s |",
            f"| 自主返航 | {'是' if data['returned_home'] else '否'} |",
            f"| 设备总数 | {data['total_devices']} |",
            f"| 已完成设备 | {data['completed_devices']} |",
            f"| 检出异常设备 | {data['abnormal_devices']} |",
            f"| 失败设备 | {data['failed_devices']} |",
            f"| 跳过设备 | {data['skipped_devices']} |",
            '',
            '## 2. 逐台设备巡检明细',
            '',
            '| 设备 ID | 期望类型 | 生命周期终态 | 视觉检出 | 状态/异常 | 置信度 | 读数 | 重试 | 失败/诊断说明 | 证据图像 |',
            '|---|---|---|---|---|---:|---:|---:|---|---|',
        ]
        for r in data['records']:
            reading = '-' if r['estimated_reading'] is None else f"{r['estimated_reading']:.2f} MPa"
            img = Path(r['annotated_image_path']).name if r['annotated_image_path'] else '-'
            reason = r['failure_reason'] or r['diagnostic_status']
            lines.append(
                f"| `{r['device_id']}` | `{r['device_type']}` | `{r['lifecycle_state']}` | "
                f"`{r['detected_device_type']}` | `{r['device_state']}/{r['anomaly_type']}` | "
                f"{r['confidence']:.2f} | {reading} | {r['retry_count']} | {reason} | `{img}` |"
            )
        lines.extend([
            '',
            '> 说明：视觉异常检测结果仅代表仿真视觉特征告警，不等同于真实工业设备物理故障确认。',
            '',
        ])
        return '\n'.join(lines)

    @staticmethod
    def _render_html(data: dict) -> str:
        rows = []
        for r in data['records']:
            badge_cls = 'ok'
            if r['lifecycle_state'] == 'ANOMALY_DETECTED':
                badge_cls = 'err'
            elif r['lifecycle_state'] != 'COMPLETED':
                badge_cls = 'warn'
            rows.append(
                f"<tr><td>{r['device_id']}</td><td>{r['device_type']}</td>"
                f"<td><span class='badge {badge_cls}'>{r['lifecycle_state']}</span></td>"
                f"<td>{r['detected_device_type']}</td><td>{r['device_state']} / {r['anomaly_type']}</td>"
                f"<td>{r['confidence']:.2f}</td><td>{r['retry_count']}</td>"
                f"<td>{r['failure_reason'] or r['diagnostic_status']}</td>"
                f"<td>{r['annotated_image_path'] or '-'}</td></tr>"
            )
        return (
            '<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">'
            f"<title>SkySentinel Inspection Report — {data['mission_id']}</title>"
            '<style>body{font-family:system-ui,sans-serif;background:#0f1720;color:#e2e8f0;padding:24px;}'
            'table{border-collapse:collapse;width:100%;margin-top:16px;}'
            'th,td{border:1px solid #334155;padding:8px 10px;text-align:left;font-size:13px;}'
            'th{background:#1e293b;color:#38bdf8;}'
            '.badge{padding:2px 8px;border-radius:4px;font-weight:600;}'
            '.ok{background:#14532d;color:#86efac;}.err{background:#7f1d1d;color:#fca5a5;}'
            '.warn{background:#78350f;color:#fde68a;}</style></head><body>'
            f"<h1>SkySentinel 工业巡检报告 — {data['mission_id']}</h1>"
            f"<p>状态: <b>{data['mission_state']}</b> | 耗时: <b>{data['inspection_duration_sec']:.2f}s</b> | "
            f"返航: <b>{'是' if data['returned_home'] else '否'}</b> | 总数: <b>{data['total_devices']}</b> | "
            f"完成: <b>{data['completed_devices']}</b> | 异常: <b>{data['abnormal_devices']}</b> | "
            f"失败: <b>{data['failed_devices']}</b> | 跳过: <b>{data['skipped_devices']}</b></p>"
            '<table><thead><tr><th>Device</th><th>Type</th><th>Lifecycle</th><th>Detected</th>'
            '<th>State/Anomaly</th><th>Conf</th><th>Retries</th><th>Reason/Diag</th><th>Annotated Image</th></tr></thead>'
            f"<tbody>{''.join(rows)}</tbody></table></body></html>"
        )
