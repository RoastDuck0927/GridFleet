export type VisualDimensions={robotLength:number;robotWidth:number;robotHeight:number;palletLength:number;palletWidth:number;palletClearance:number;cargoHeight:number;liftHeight:number};
export function visualDimensions(config:Record<string,unknown>|undefined):VisualDimensions{
 const value=(key:string,fallback:number,allowZero=false)=>{const n=config?.[key];return typeof n==='number'&&Number.isFinite(n)&&(allowZero?n>=0:n>0)?n:fallback};
 return {robotLength:value('robot_length',.7),robotWidth:value('robot_width',.7),robotHeight:value('robot_height',.18),
  palletLength:value('pallet_length',.85),palletWidth:value('pallet_width',.85),palletClearance:value('pallet_clearance',.25),
  cargoHeight:value('cargo_total_height',1.2),liftHeight:value('lift_height',.08,true)};
}
