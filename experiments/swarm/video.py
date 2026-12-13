"""Read only recorded simulation outputs. Each movie pairs both runs for a seed."""
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import imageio_ffmpeg as ff

def font(size):
    return ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf',size)

title,label,small=font(29),font(19),font(16)
ink='#f0f5fa'
orange='#ffae53'
mint='#56ffd0'
bg='#101928'
palette=np.array([[32,46,63],[72,105,123],[251,249,227],[98,77,153],[225,168,255]],np.uint8)

def pixel(xy):
    return (180+20*xy[1],180-20*xy[0])

def movie(seed):
    data=[]
    for mode in ('independent','lossy'):
        with np.load(f'build/{seed}-{mode}.npz') as archive:
            data.append(dict(archive))
    times=data[0]['times']
    writer=ff.write_frames(f'seed-{seed}.mp4',(1280,960),fps=24,codec='libx264',
                           output_params=['-crf','18','-preset','veryfast','-movflags','+faststart'],quality=None)
    writer.send(None)
    for frame in range(24*25):
        t=min(frame/8,71.99)
        k=max(0,np.searchsorted(times+.4,t,side='right')-1)
        if frame==0 or k!=last or (frame==4):
            canvas=Image.new('RGB',(1280,960),bg)
            draw=ImageDraw.Draw(canvas)
            draw.text((28,15),f'SAFMC   /   Seed {seed}',font=title,fill=ink)
            for x,txt,color in [(30,'True path',mint),(152,'SLAM path',orange),(290,'Own free','#94c8dd'),
                                (415,'Own hit',ink),(535,'Peer-only free','#b59aea'),(716,'Peer-only hit','#e1a8ff'),
                                (886,'Reference walls + pillars','#adbbc8')]:
                draw.text((x,61),txt,font=small,fill=color)
            for row,d in enumerate(data):
                top=110+row*414
                draw.text((18,top+157),['SOLO','LOSSY'][row],font=label,fill=ink)
                for i in range(3):
                    left=110+386*i
                    cells=d['maps'][k,i].copy()
                    cells[(d['own'][k,i]==0)&(cells>0)]+=2
                    if t<.4:
                        cells[:]=0
                    rgb=palette[cells]
                    rgb[d['surface']&(cells==0)]=[118,134,149]
                    tile=Image.fromarray(rgb)
                    pen=ImageDraw.Draw(tile)
                    if k:
                        pen.line([pixel(p) for p in d['estimates'][k,i,:k+1]],fill=orange,width=3)
                    canvas.paste(tile,(left,top+27))
                    solves=d['commits'][:k+1,i].sum()
                    draw.text((left,top),f'Drone {i}      PGO {solves}',font=label,fill=ink)
                    if d['commits'][k,i]:
                        draw.text((left+208,top),'POSES UPDATED',font=small,fill=orange)
        last=k
        sent,lost,received,recoveries=data[1]['network'][k]
        draw_stats = f'Packets lost  {lost}/{sent}       Peer scans received  {received}       Token recoveries  {recoveries}'
        ImageDraw.Draw(canvas).rectangle((0,915,1280,959),fill=bg)
        ImageDraw.Draw(canvas).text((110,922),draw_stats,font=label,fill=ink)
        image=canvas.copy()
        draw=ImageDraw.Draw(image)
        draw.text((867,19),f'{t:05.1f} s    /    Node {k+1 if t>=.4 else 0:02d}    /    3×',font=label,fill=ink)
        for row,d in enumerate(data):
            for i in range(3):
                x,y=110+386*i,137+414*row
                path=d['tracks'][i,:int(t*24)+1]
                points=[(x+u,y+v) for u,v in map(pixel,path[::3])]
                u,v=pixel(path[-1])
                draw.line(points+[(x+u,y+v)],fill=mint,width=1)
                draw.ellipse((x+u-5,y+v-5,x+u+5,y+v+5),fill=mint,outline=bg)
                if t>=.4:
                    u,v=pixel(d['estimates'][k,i,k])
                    draw.rectangle((x+u-3,y+v-3,x+u+3,y+v+3),fill=orange)
        if frame==570:
            image.save(f'seed-{seed}.png')
        writer.send(image.tobytes())
    writer.close()

if __name__=='__main__':
    for seed in [17,42,83]:
        movie(seed)
