## Notes

### Verden
- Arm predifined 5 joints -->  to-finger parallellgriper(lager selv)
- Verden: Band som beveger seg og bøtter bak bannet. 

### Classes
- Plast --> blå
- Papir--> brun
- Metal --> Grå
- Glass --> grønn 

#### Resultater
Eksperiment: armens hastighet 20/40/70/100 % × 5 oppsett (seed 1–5), stille bånd, samme Kp.

4 målinger (én rad per objekt i CSV):
- **Riktig bøtte (%)**: virker sorteringen? Ser etter: holder den 100 % ved høy fart?
- **Grepsfeil (mm)**: griper vs objektets senter. Ser etter: øker den med farten?
- **Posefeil (mm)**: goal pose vs act pose, ved grep og ved slipp (TA: "ideelt =="). Ser etter: ~0 mm når armen står stille, uansett fart?
- **Tid per objekt (s)**: hvor mye raskere blir det? Ser etter: hvor stopper gevinsten?

Hovedspørsmål: hvor begynner presisjonen å falle når farten øker, og hva koster den i tid?


### Repport
- Teori: Det du ikke kunne før 


### Notes teacher 
- Et område for å se og et for å plukke opp.
- Teste effekt. --> legge til kp gain. 
- goal pose, act pose . idelt == 
- tune kontroller.  
- optimilizere hastighet. --> ms til second . kortere scan per ms. 
- Metric:1) pose til gripperen til object,2) 