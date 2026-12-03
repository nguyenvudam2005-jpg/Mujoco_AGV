"""Render one self-contained Markdown report from the run's structured evidence."""
import json
from pathlib import Path
import sys


def write_report(run_dir, result):
    run_dir = Path(run_dir)
    lines = [f"# {result.get('batch', 'Automation')}", '',
             f"**Trạng thái: {result.get('status', 'NOT_RUN')}**", '',
             f"Thư mục bằng chứng: `{run_dir}`", '',
             '## Môi trường và cấu hình', '', '```json',
             json.dumps(result.get('environment', {}), ensure_ascii=False, indent=2), '```', '',
             '## Kết quả kiểm tra', '']
    for check in result.get('checks', []):
        lines.append(f"- **{check.get('status', 'NOT_RUN')} — {check.get('name', '')}:** {check.get('detail', '')}")
    if 'historical_user_report' in result:
        lines.extend(['', '## Tham chiếu người dùng cung cấp — chưa xác minh CSV', '', '```json',
                      json.dumps(result['historical_user_report'], ensure_ascii=False, indent=2), '```'])
    if 'existing_evidence' in result:
        lines.extend(['', '## Dữ liệu A/B/C sẵn có', '', '```json',
                      json.dumps(result['existing_evidence'], ensure_ascii=False, indent=2), '```'])
    if 'comparison' in result:
        lines.extend(['', '## So sánh đối chứng', '', '```json',
                      json.dumps(result['comparison'], ensure_ascii=False, indent=2), '```'])
    if result.get('scenarios'):
        lines.extend(['', '## Kết quả từng lượt', '',
                      'RMSE/STD theo từng mẫu PID, cửa sổ và thông số được ghi kèm. '
                      'Các giá trị PID và physics không đồng bộ; không so sánh khác phương pháp.', ''])
        for scenario in result['scenarios']:
            lines.extend([f"### {scenario.get('name')} — {scenario.get('status')}", '', '```json',
                          json.dumps(scenario, ensure_ascii=False, indent=2), '```', ''])
    lines.extend(['', '## Tiêu chí và giới hạn', ''])
    for item in result.get('limitations', []):
        lines.append(f'- {item}')
    lines.extend(['', '## Lỗi và bước tiếp theo', ''])
    errors = result.get('errors', [])
    lines.extend(f'- {entry}' for entry in errors)
    lines.extend(f'- {entry}' for entry in result.get('next_steps', []))
    if not errors and not result.get('next_steps'):
        lines.append('- Không có lỗi hoặc bước tiếp theo được ghi nhận.')
    for label, excerpt in result.get('log_excerpts', {}).items():
        lines.extend(['', f'## {label} — đoạn cuối log', '', '```text', excerpt, '```'])
    lines.append('')
    (run_dir / 'REPORT.md').write_text('\n'.join(lines), encoding='utf-8')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit('usage: generate_report.py RUN_DIRECTORY')
    path = Path(sys.argv[1])
    summary = json.loads((path / 'summary.json').read_text(encoding='utf-8'))
    if (path / 'REPORT.md').exists():
        raise SystemExit('REPORT.md already exists; evidence is never overwritten')
    write_report(path, summary)
