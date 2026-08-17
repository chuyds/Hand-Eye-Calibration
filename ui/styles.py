"""全局样式：浅色工控台，钢青主色 + 琥珀强调。"""

# 字体：Windows 常见可读组合（避免 Inter/Roboto/Arial 默认栈观感）
FONT_UI = '"Bahnschrift", "Microsoft YaHei UI", "Segoe UI", sans-serif'
FONT_MONO = '"Cascadia Mono", "Consolas", "Microsoft YaHei UI", monospace'

APP_STYLE = f"""
QMainWindow, QWidget#centralRoot {{
    background: qlineargradient(
        x1:0, y1:0, x2:1, y2:1,
        stop:0 #e8eef4,
        stop:0.45 #f2f5f8,
        stop:1 #e4ebe6
    );
    color: #1c2a33;
    font-family: {FONT_UI};
    font-size: 13px;
}}

QLabel#brandTitle {{
    font-family: {FONT_UI};
    font-size: 22px;
    font-weight: 600;
    letter-spacing: 1px;
    color: #0f2a36;
}}

QLabel#brandSub {{
    font-size: 12px;
    color: #5a6f7a;
}}

QLabel#sectionLabel {{
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 1.2px;
    color: #4a6570;
    margin-top: 4px;
}}

QLabel#statusChip {{
    font-size: 11px;
    padding: 4px 10px;
    border-radius: 4px;
    background: #d9e2e8;
    color: #3d5260;
}}

QLabel#statusChip[state="on"] {{
    background: #c8e6d4;
    color: #1b5e3b;
}}

QLabel#statusChip[state="off"] {{
    background: #e2e7eb;
    color: #6a7a84;
}}

QLabel#statusChip[state="busy"] {{
    background: #f3e0b8;
    color: #7a5300;
}}

QFrame#sidePanel {{
    background: rgba(255, 255, 255, 0.72);
    border: 1px solid rgba(28, 55, 68, 0.10);
    border-radius: 10px;
}}

QFrame#previewFrame {{
    background: #121a20;
    border: 1px solid rgba(15, 42, 54, 0.35);
    border-radius: 10px;
}}

QLabel#previewLabel {{
    background: transparent;
    color: #8a9aa3;
    font-size: 15px;
    border-radius: 10px;
}}

QPushButton {{
    background: #f7fafb;
    border: 1px solid #b7c6ce;
    border-radius: 6px;
    padding: 8px 12px;
    color: #1c2a33;
    min-height: 18px;
}}

QPushButton:hover {{
    background: #eef5f8;
    border-color: #7a9eab;
}}

QPushButton:pressed {{
    background: #dce8ed;
}}

QPushButton:disabled {{
    background: #eef1f3;
    color: #9aa7ae;
    border-color: #d5dde2;
}}

QPushButton#btnPrimary {{
    background: #1f6f7a;
    border: 1px solid #185860;
    color: #ffffff;
    font-weight: 600;
    padding: 10px 14px;
}}

QPushButton#btnPrimary:hover {{
    background: #25838f;
}}

QPushButton#btnPrimary:pressed {{
    background: #185860;
}}

QPushButton#btnPrimary:disabled {{
    background: #a8c4c8;
    border-color: #9bb6ba;
    color: #eef6f7;
}}

QPushButton#btnAccent {{
    background: #c9782a;
    border: 1px solid #a65f1c;
    color: #ffffff;
    font-weight: 600;
}}

QPushButton#btnAccent:hover {{
    background: #d98636;
}}

QPushButton#btnAccent:disabled {{
    background: #e0c4a4;
    border-color: #d4b58e;
    color: #f7efe6;
}}

QPushButton#btnGhost {{
    background: transparent;
    border: 1px solid #c2d0d7;
}}

QListWidget {{
    background: #fbfcfd;
    border: 1px solid #c9d5dc;
    border-radius: 6px;
    padding: 4px;
    outline: none;
}}

QListWidget::item {{
    padding: 8px 10px;
    border-radius: 4px;
    margin: 2px 0;
}}

QListWidget::item:selected {{
    background: #d7ebef;
    color: #0f2a36;
}}

QListWidget::item:hover {{
    background: #eaf3f5;
}}

QSpinBox {{
    background: #fbfcfd;
    border: 1px solid #c9d5dc;
    border-radius: 6px;
    padding: 6px 8px;
    min-height: 22px;
}}

QSpinBox:focus {{
    border-color: #1f6f7a;
}}

QTextEdit#logView {{
    background: #0f1a20;
    color: #c5d5dd;
    border: 1px solid #24343c;
    border-radius: 6px;
    font-family: {FONT_MONO};
    font-size: 12px;
    padding: 8px;
}}

QFrame#divider {{
    background: rgba(28, 55, 68, 0.12);
    max-height: 1px;
    border: none;
}}
"""
