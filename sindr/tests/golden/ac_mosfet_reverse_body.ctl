option reltol=1e-9 vntol=1e-12 abstol=1e-15
op
print v(d) i(vs)
alter @vx[acmag] = 1
ac dec 1 1k 1meg
let mag = mag(v(d))
let ph = 180/pi*cph(v(d))
wrdata @OUT@ mag ph
