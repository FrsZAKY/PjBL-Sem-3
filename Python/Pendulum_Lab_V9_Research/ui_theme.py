"""Light industrial dashboard theme. No additional package requirements."""
from tkinter import ttk
from tkinter import font as tkfont

BG = '#edf2f8'
WHITE = '#ffffff'
NAVY = '#102d50'
INK = '#183452'
MUTED = '#60758c'
LINE = '#d6e1ed'
BLUE = '#2266ad'
PALE = '#e7eff9'
GREEN = '#177950'
RED = '#b82c42'
AMBER = '#b16c17'


def install(root):
    root.configure(bg=BG)
    for name in ('TkDefaultFont','TkTextFont','TkMenuFont','TkHeadingFont'):
        f = tkfont.nametofont(name)
        f.configure(family='DejaVu Sans',size=10)
    root.option_add('*TCombobox*Listbox.background',WHITE)
    root.option_add('*TCombobox*Listbox.foreground',INK)
    root.option_add('*TCombobox*Listbox.selectBackground',BLUE)
    root.option_add('*TCombobox*Listbox.selectForeground',WHITE)
    s=ttk.Style(root)
    if 'clam' in s.theme_names(): s.theme_use('clam')
    s.configure('.',background=WHITE,foreground=INK,font=('TkDefaultFont',10),bordercolor=LINE,lightcolor=LINE,darkcolor=LINE,troughcolor=PALE,focuscolor=BLUE)
    s.configure('TFrame',background=WHITE)
    s.configure('Shell.TFrame',background=BG)
    s.configure('TLabel',background=WHITE,foreground=INK)
    s.configure('Title.TLabel',font=('TkDefaultFont',15,'bold'),foreground=NAVY)
    s.configure('Metric.TLabel',font=('TkDefaultFont',11,'bold'),foreground=NAVY)
    s.configure('Muted.TLabel',foreground=MUTED)
    s.configure('TButton',background=WHITE,foreground=NAVY,bordercolor=LINE,lightcolor=WHITE,darkcolor=WHITE,padding=(9,6),relief='flat')
    s.map('TButton',background=[('disabled',BG),('pressed','#d5e3f5'),('active',PALE)],foreground=[('disabled','#9aaaba')],bordercolor=[('active',BLUE)])
    s.configure('Primary.TButton',background=NAVY,foreground=WHITE,bordercolor=NAVY,lightcolor=NAVY,darkcolor=NAVY,padding=(11,6),font=('TkDefaultFont',10,'bold'))
    s.map('Primary.TButton',background=[('disabled','#91a5ba'),('pressed','#163b66'),('active',BLUE)],foreground=[('disabled',WHITE),('active',WHITE)],bordercolor=[('active',BLUE)])
    s.configure('Record.TButton',background='#e4f2ed',foreground=GREEN,bordercolor='#c4e3d3',font=('TkDefaultFont',10,'bold'),padding=(10,6))
    s.map('Record.TButton',background=[('active','#cce8da'),('pressed','#bbdfcf')])
    for name in ('TEntry','TCombobox','TSpinbox'):
        s.configure(name,fieldbackground=WHITE,background=PALE,foreground=INK,insertcolor=NAVY,bordercolor=LINE,padding=4,arrowsize=12)
        s.map(name,fieldbackground=[('readonly',WHITE),('disabled',BG)],foreground=[('disabled','#8c9daf')],bordercolor=[('focus',BLUE)])
    s.configure('TCheckbutton',background=WHITE,foreground=MUTED)
    s.map('TCheckbutton',background=[('active',PALE)])
    s.configure('TNotebook',background=BG,borderwidth=0,tabmargins=(0,0,0,0))
    s.configure('TNotebook.Tab',background=PALE,foreground=MUTED,padding=(13,8),borderwidth=0,focuscolor=PALE)
    s.map('TNotebook.Tab',background=[('selected',NAVY),('active','#dce8f7')],foreground=[('selected',WHITE),('active',NAVY)],expand=[('selected',(0,0,0,0))])
    s.configure('TLabelframe',background=WHITE,bordercolor=LINE,relief='solid',borderwidth=1)
    s.configure('TLabelframe.Label',background=WHITE,foreground=MUTED,font=('TkDefaultFont',9,'bold'))
    s.configure('TPanedwindow',background=BG)
    s.configure('Sash',sashthickness=7,background=BG)
    s.configure('Treeview',background=WHITE,fieldbackground=WHITE,foreground=INK,rowheight=29,borderwidth=0,font=('TkDefaultFont',10))
    s.configure('Treeview.Heading',background=NAVY,foreground=WHITE,font=('TkDefaultFont',10,'bold'),relief='flat',padding=(6,8))
    s.map('Treeview.Heading',background=[('active',BLUE)])
    s.map('Treeview',background=[('selected','#dbe8fa')],foreground=[('selected',NAVY)])
    s.configure('TScrollbar',background='#c8d6e6',troughcolor=BG,bordercolor=BG,arrowcolor=MUTED,arrowsize=11)
    s.configure('Review.Horizontal.TProgressbar',background=BLUE,troughcolor=PALE,bordercolor=PALE,lightcolor=BLUE,darkcolor=BLUE,thickness=8)
    return s


def plot_style(ax):
    ax.set_facecolor(WHITE)
    ax.grid(True,color='#e0e8f1',linewidth=.65,alpha=1)
    ax.set_axisbelow(True)
    ax.tick_params(colors=MUTED,labelsize=8,length=3)
    for key,spine in ax.spines.items():
        spine.set_visible(key in ('left','bottom'))
        spine.set_color(LINE)
    ax.xaxis.label.set_color(INK)
    ax.yaxis.label.set_color(INK)
    legend=ax.get_legend()
    if legend:
        legend.get_frame().set_facecolor(WHITE)
        legend.get_frame().set_edgecolor(LINE)
        for t in legend.get_texts(): t.set_color(INK)


def figure_style(fig):
    fig.set_facecolor(WHITE)
    for ax in fig.axes: plot_style(ax)
