"""Frozen residual process from the completed two-route scaled-c experiment."""
import numpy as np
from scipy.fft import rfft, irfft, rfftfreq, next_fast_len
from scipy.special import expit

def components(x, family, runs, seed):
    rng=np.random.default_rng(seed)
    ds,pad=5,6000
    n=next_fast_len(int(np.ceil((x[-1]+2*pad)/ds))+1)
    omega=2*np.pi*rfftfreq(n,d=ds)
    q=(x+pad)/ds;ii,w=q.astype(int),q-q.astype(int)
    def field(ell):
        t=np.exp(-.25*ell*ell*omega*omega)
        weights=np.full(len(t),2.);weights[0]=1
        if n%2==0:weights[-1]=1
        gain=np.sqrt(np.sum(weights*t*t)/n)
        a=irfft(rfft(rng.standard_normal((runs,n)),axis=1)*t,n=n,axis=1)/gain
        return a[:,ii]*(1-w)+a[:,ii+1]*w
    if family=='chenghua':
        corr=np.sqrt(.65)*field(55)+np.sqrt(.35)*field(180)
        env=np.exp(.2*field(1000)-.2**2)
    else:
        corr=np.sqrt(.5)*field(70)+np.sqrt(.5)*field(280)
        gate=.12+.88*expit((field(1500)+.4)/.12)
        nodes,weights=np.polynomial.hermite.hermgauss(160)
        norm=np.sqrt(np.sum(weights*(.12+.88*expit((np.sqrt(2)*nodes+.4)/.12))**2)/np.sqrt(np.pi))
        env=gate/norm*np.exp(.15*field(3000)-.15**2)
    white=rng.standard_normal((runs,len(x)))
    heavy_uniform=rng.random((runs,len(x)))
    pulses=np.zeros_like(white);events=[]
    rate=.35 if family=='chenghua' else .025
    amplitude=.018 if family=='chenghua' else .015
    for k in range(runs):
        row_events=[]
        for j in range(rng.poisson(rate*x[-1]/1000)):
            center=rng.uniform(0,x[-1]);index=int(np.abs(x-center).argmin())
            width=int(rng.choice([1,2,3],p=[.6,.2,.2]))
            ids=np.arange(index,min(index+width,len(x)));ids=ids[x[ids]-x[index]<=100]
            amp=float(rng.normal(0,amplitude))
            shape=np.ones(len(ids)) if len(ids)<3 else np.array([.65,1,.65])
            pulses[k,ids]+=amp*shape
            row_events.append(dict(indices=ids.tolist(),center_m=float(center),amplitude_m=amp))
        events.append(row_events)
    return corr,env,white,heavy_uniform,pulses,events

def combine(parts,p):
    corr,env,white,uniform,pulses,_=parts
    prob,scale=p['local_heavy_probability'],p['local_heavy_scale']
    local=white*np.where(uniform<prob,scale,1)/np.sqrt(1+prob*(scale*scale-1))
    background=env*p['correlated_sigma_m']*corr
    local=env*p['local_sigma_m']*local
    return background+local+pulses,background,local,pulses
