option reltol=1e-9 vntol=1e-12 abstol=1e-15
alter @v1[acmag] = 1
noise v(a) v1 dec 5 10 1g
setplot noise1
wrdata @OUT@ onoise_spectrum inoise_spectrum
