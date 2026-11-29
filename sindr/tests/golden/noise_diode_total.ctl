alter @v1[acmag] = 1
noise v(a) v1 dec 1 1 1meg
setplot noise2
let idx = vector(1)
wrdata @OUT@ idx onoise_total inoise_total
