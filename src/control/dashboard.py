# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
"""Responsive full-screen simulator presentation using Python's Tk bindings."""

import tkinter as tk

import cv2
import numpy as np


def fit(image: np.ndarray, width: int, height: int) -> tuple[np.ndarray, tuple[int, int], float]:
    scale = min(width / image.shape[1], height / image.shape[0])
    w, h = max(1, round(image.shape[1]*scale)), max(1, round(image.shape[0]*scale))
    return cv2.resize(image, (w,h), interpolation=cv2.INTER_LINEAR), ((width-w)//2, (height-h)//2), scale


def compose(front: np.ndarray, bird: np.ndarray, chase: np.ndarray | None, width: int, height: int,
            lines: list[str]) -> np.ndarray:
    """Keep annotations and their source imagery within the same scaled panel."""
    width, height = max(320,width), max(240,height)
    output = np.full((height,width,3), (23,22,20), np.uint8)
    inset = max(5,width//150)
    sidebar = int(width*.32)
    footer = max(75,round(height*.17))
    content = height-footer-inset
    cells = [(front,inset,inset,width-sidebar-2*inset,content-inset)]
    if chase is None:
        cells.append((bird,width-sidebar,inset,sidebar-inset,content-inset))
    else:
        cells.extend([(chase,width-sidebar,inset,sidebar-inset,content//2-inset),
                      (bird,width-sidebar,content//2+inset,sidebar-inset,content//2-inset)])
    for image,x,y,w,h in cells:
        output[y:y+h,x:x+w]=(16,16,15)
        panel,(dx,dy),_=fit(image,w,h)
        output[y+dy:y+dy+panel.shape[0],x+dx:x+dx+panel.shape[1]]=panel
    cv2.rectangle(output,(inset,content+inset),(width-inset,height-inset),(42,37,31),-1)
    for index,line in enumerate(lines[:4]):
        font=cv2.FONT_HERSHEY_SIMPLEX
        scale=min(max(.35,width/1550), (width-4*inset)/max(1,cv2.getTextSize(line,font,1,1)[0][0]))
        cv2.putText(output,line,(2*inset,content+inset+int((index+.83)*(footer-2*inset)/4)),
                    font,scale,(235,232,225),1 if width<1400 else 2,cv2.LINE_AA)
    return output


def front_view(rgb, fused, tracks, projection):
    """Draw attached annotations with viewport-aware collision avoidance."""
    view=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
    height,width=view.shape[:2]
    tracked={item.detection_id:item for item in tracks if item.detection_id is not None}
    point_ids={point for item in fused for point in item.selected_indices}
    if projection is not None:
        for pixel,key in zip(projection.pixels.astype(int),projection.indices):
            if key in point_ids:
                cv2.circle(view,tuple(pixel),2,(65,220,110),-1)
    placed=[]
    for item in fused:
        x1,y1,x2,y2=map(int,item.box)
        color=(65,220,110) if item.valid else (60,165,245)
        cv2.rectangle(view,(x1,y1),(min(width-1,x2),min(height-1,y2)),color,1)
        track=tracked.get(item.detection_id)
        value=f'{item.ego_xyz_m[0]:.1f} m' if item.valid else 'range unavailable'
        suffix=f' | #{track.track_id} {track.relative_velocity_mps[0]:+.1f} m/s' if track else ''
        label=f'{item.class_name} {item.confidence:.2f} | {value}{suffix}'
        font=cv2.FONT_HERSHEY_SIMPLEX
        (w,h),_=cv2.getTextSize(label,font,.44,1)
        left=max(0,min(x1,width-w-8))
        for shift in (0,-18,18,-36,36,-54,54):
            top=max(0,min(height-h-7,y1-h-7+shift))
            box=(left,top,left+w+6,top+h+6)
            if any(box[0]<b[2] and b[0]<box[2] and box[1]<b[3] and b[1]<box[3] for b in placed):
                continue
            placed.append(box)
            cv2.rectangle(view,box[:2],box[2:],(17,18,18),-1)
            cv2.putText(view,label,(left+3,top+h+2),font,.44,color,1,cv2.LINE_AA)
            break
    return view


class Dashboard:
    def __init__(self):
        self.root=tk.Tk()
        self.root.title('Town01 | Phase 6 Control')
        self.root.configure(background='#161614')
        self.label=tk.Label(self.root, borderwidth=0, background='#161614')
        self.label.pack(fill='both', expand=True)
        self.fullscreen=True
        self.closed=False
        self.root.attributes('-fullscreen', True)
        self.root.bind('<F11>',self.toggle)
        for key in ('<Escape>','<q>','<Q>'):
            self.root.bind(key,self.close)
        self.root.protocol('WM_DELETE_WINDOW',self.close)
        self.root.update()

    def toggle(self, _event=None):
        self.fullscreen=not self.fullscreen
        self.root.attributes('-fullscreen',self.fullscreen)
        if not self.fullscreen:
            self.root.geometry('1280x760')

    def close(self, _event=None):
        self.closed=True

    def present(self, front, bird, chase, lines):
        self.root.update()
        if self.closed:
            return None
        image=compose(front,bird,chase,self.root.winfo_width(),self.root.winfo_height(),lines)
        rgb=cv2.cvtColor(image,cv2.COLOR_BGR2RGB)
        self.image=tk.PhotoImage(data=f'P6\n{rgb.shape[1]} {rgb.shape[0]}\n255\n'.encode()+rgb.tobytes(),
                                 format='PPM')
        self.label.configure(image=self.image)
        self.root.update_idletasks()
        return image

    def destroy(self):
        self.root.destroy()
