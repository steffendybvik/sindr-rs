option reltol=1e-9 vntol=1e-12 abstol=1e-15
alter @vin[acmag] = 1
noise v(t) vin lin 201 15k 16.8k
setplot noise1
wrdata @OUT@ onoise_spectrum inoise_spectrum
