"""Shared visual language for the control desk and its auxiliary windows."""
import sys
import tkinter as tk
from tkinter import ttk

BG = '#f3f6fa'
SURFACE = '#ffffff'
INK = '#18283f'
MUTED = '#6b7b90'
LINE = '#dde5ee'
ACCENT = '#087f8c'
LIMIT_BG = '#b93830'
NAV = '#142237'
NAV_TEXT = '#eaf1fa'
NAV_MUTED = '#afc0d4'
NAV_PANEL = '#203248'
NAV_ACTIVE = '#29455f'
NAV_LINE = '#435970'
NAV_FOCUS = '#84ccd2'
FONT = 'PingFang SC' if sys.platform == 'darwin' else 'Microsoft YaHei UI'


def apply_theme(root, px):
    """Apply once per Tcl interpreter; opening a child must not reset styles."""
    style = ttk.Style(root)
    if getattr(root._root(), '_orca_theme_ready', False):
        return style
    root._root()._orca_theme_ready = True
    style.theme_use('clam')
    root.option_add('*Font', (FONT, 10))
    root.option_add('*Background', BG)
    root.option_add('*Foreground', INK)
    style.configure('.', font=(FONT, 10), background=BG, foreground=INK,
                    bordercolor=LINE, lightcolor=LINE, darkcolor=LINE)
    style.configure('TFrame', background=BG)
    style.configure('Card.TFrame', background=SURFACE)
    style.configure('TLabel', background=BG)
    style.configure('Muted.TLabel', foreground=MUTED)
    style.configure('Card.TLabel', background=SURFACE)
    style.configure('CardTitle.TLabel', background=SURFACE, font=(FONT, 11, 'bold'))
    style.configure('TNotebook', background=BG, bordercolor=LINE, borderwidth=1)
    style.configure('TNotebook.Tab', background='#e9eff5', foreground=MUTED,
                    padding=(px(12), px(6)), font=(FONT, 10))
    # Clam's selected-tab padding would override the fixed padding above.
    style.map('TNotebook.Tab', padding=[],
              background=[('selected', SURFACE), ('active', '#e0eaf2')],
              foreground=[('selected', INK), ('active', INK)])
    style.configure('TCheckbutton', background=BG, padding=(0, px(4)))
    style.map('TCheckbutton', background=[('active', BG)])
    style.configure('TButton', background=SURFACE, foreground=INK, borderwidth=1,
                    relief='flat', padding=(px(12), px(8)), focusthickness=1,
                    focuscolor=ACCENT, anchor='center')
    style.map('TButton', background=[('disabled', '#edf1f6'), ('pressed', '#d9e9ed'),
                                   ('active', '#e8f2f4')],
              foreground=[('disabled', '#8b98aa')])
    style.configure('Launch.TButton', padding=(px(12), px(9)))
    style.configure('Sidebar.TButton', font=(FONT, 10), background=NAV_PANEL, foreground=NAV_TEXT,
                    bordercolor=NAV_LINE, lightcolor=NAV_LINE, darkcolor=NAV_LINE,
                    focuscolor=NAV_FOCUS, padding=(px(9), px(7)))
    style.map('Sidebar.TButton',
              background=[('disabled', NAV), ('pressed', '#263e56'), ('active', NAV_ACTIVE)],
              foreground=[('disabled', NAV_MUTED), ('!disabled', NAV_TEXT)],
              bordercolor=[('focus', NAV_FOCUS), ('!focus', NAV_LINE)])
    style.configure('SidebarApply.TButton', font=(FONT, 10, 'bold'), background=ACCENT, foreground='white',
                    bordercolor=ACCENT, lightcolor=ACCENT, darkcolor=ACCENT,
                    focuscolor=NAV_FOCUS, padding=(px(10), px(7)))
    style.map('SidebarApply.TButton',
              background=[('pressed', '#05616b'), ('active', '#096e79')],
              foreground=[('!disabled', 'white')],
              bordercolor=[('focus', NAV_FOCUS), ('!focus', ACCENT)])
    style.configure('Primary.TButton', background=ACCENT, foreground='white',
                    bordercolor=ACCENT, font=(FONT, 10, 'bold'), padding=(px(16), px(10)))
    style.map('Primary.TButton', background=[('disabled', '#dfe9ed'), ('pressed', '#05616b'),
                                           ('active', '#096e79')],
              foreground=[('disabled', '#81939d'), ('!disabled', 'white')])
    style.configure('Danger.TButton', background='#fff0ef', foreground='#b3423a',
                    bordercolor='#f1d5d1', font=(FONT, 10, 'bold'))
    style.map('Danger.TButton', background=[('active', '#fbe0dc'), ('pressed', '#f5cdc6')])
    style.configure('Jog.TButton', font=(FONT, 13, 'bold'), padding=(px(16), px(8)))
    # Movement feedback follows the held arrow, not the mouse hover location.
    style.map('Jog.TButton',
              background=[('disabled', '#edf1f6'), ('pressed', '#064651'), ('active', SURFACE)],
              foreground=[('disabled', '#8b98aa'), ('pressed', 'white'), ('active', INK)])
    style.configure('Limit.Jog.TButton', background=LIMIT_BG, foreground='white',
                    bordercolor=LIMIT_BG, focuscolor='white')
    style.map('Limit.Jog.TButton',
              background=[('disabled', LIMIT_BG), ('pressed', '#972c26'),
                          ('active', '#a9322b'), ('!disabled', LIMIT_BG)],
              foreground=[('disabled', 'white'), ('!disabled', 'white')])
    for name in ('TEntry', 'Launch.TEntry', 'TSpinbox', 'TCombobox'):
        style.configure(name, fieldbackground=SURFACE, background=SURFACE,
                        padding=px(7), borderwidth=1, arrowsize=px(13))
        style.map(name, fieldbackground=[('readonly', SURFACE), ('disabled', '#edf1f6')])
    style.configure('Sidebar.TSpinbox', font=(FONT, 10), fieldbackground=NAV_PANEL,
                    background=NAV_PANEL, foreground=NAV_TEXT, arrowcolor=NAV_TEXT,
                    bordercolor=NAV_LINE, lightcolor=NAV_LINE, darkcolor=NAV_LINE,
                    insertcolor=NAV_TEXT, selectbackground=NAV_ACTIVE, selectforeground=NAV_TEXT,
                    padding=(px(8), px(6)), borderwidth=1, arrowsize=px(12))
    style.map('Sidebar.TSpinbox',
              fieldbackground=[('!disabled', NAV_PANEL)],
              bordercolor=[('focus', NAV_FOCUS), ('!focus', NAV_LINE)])
    for name in ('Treeview', 'Launch.Treeview'):
        style.configure(name, background=SURFACE, fieldbackground=SURFACE,
                        foreground=INK, rowheight=px(34), borderwidth=0, font=(FONT, 10))
        style.map(name, background=[('selected', '#dceff1')], foreground=[('selected', '#075b66')])
        style.configure(name + '.Heading', background='#eaf0f6', foreground=MUTED,
                        font=(FONT, 9, 'bold'), padding=(px(10), px(10)), relief='flat')
    style.configure('Vertical.TScrollbar', background='#c5d1df', troughcolor=BG,
                    borderwidth=0, arrowsize=px(12))
    style.configure('Horizontal.TScrollbar', background='#c5d1df', troughcolor=BG,
                    borderwidth=0, arrowsize=px(12))
    return style


def show_pressed_arrow(minus, plus, sign):
    """Mirror mouse or keyboard hold state without invoking either button."""
    for button, direction in ((minus, -1), (plus, 1)):
        button.state(['pressed' if sign == direction else '!pressed'])


def card(parent, px, padding=16):
    return tk.Frame(parent, bg=SURFACE, padx=px(padding), pady=px(padding),
                    highlightbackground=LINE, highlightthickness=1)
