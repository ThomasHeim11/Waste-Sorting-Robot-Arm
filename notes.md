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

**Hovedeksperiment: armens hastighet vs presisjon** (valgt etter samtale med lærer: start enkelt)

| | |
|---|---|
| Spørsmål | Hvordan påvirker armens hastighet presisjonen ved plukking og slipp, og andelen objekter i riktig bøtte? |
| Oppsett | Én arm. Bånd som stopper når roboten sorterer. Ett område der kameraet ser, og et annet der armen plukker. |
| Varierer | Armens hastighet (MoveIt-skalering), 4 nivåer, f.eks. 20 %, 40 %, 70 %, 100 % |
| Fast | Kontrollerens Kp (`position_proportional_gain`) tunes én gang og holdes fast |
| Målinger | **Gripepresisjon:** mm mellom griperen og objektets senter ved grep (goal pose vs act pose)<br>**Slippnøyaktighet:** mm mellom bøttas senter og der objektet lander<br>**Riktig bøtte:** % av objektene som havner i riktig bøtte<br>**Syklustid:** sekunder per objekt, fra roboten starter mot objektet til den er klar for neste |
| Kjøringer | 4 hastigheter × 10 kjøringer, samme objekter hver gang (fast seed) |
| Resultat | Graf av målingene mot hastighet: hvor begynner presisjonen å falle? |

**Valgfritt senere (bare hvis tid)**
- **A: Legge vs kaste:** sammenligne med Raptopoulos 2020 (kaste vs legge, Delta-robot) og Zeng 2019 (TossingBot)
- **E: To armer deler arbeidet:** nærmeste arm / først ledig / egen fordeler


### Repport
- Teori: Det du ikke kunne før 


### Notes teacher 
- Et område for å se og et for å plukke opp.
- Teste effekt. --> legge til kp gain. 
- goal pose, act pose . idelt == 
- tune kontroller.  
- optimilizere hastighet. --> ms til second . kortere scan per ms. 
- Metric:1) pose til gripperen til object,2) 