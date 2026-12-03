// A DOM double, with SVG namespaces, that forbids HTML rebuilds and layout reads.
export class Element {
 constructor(tag, document, namespace = null) {
  this.tagName = tag;this.ownerDocument = document;this.namespaceURI = namespace;
  this.dataset = {};this.children = [];this.attributes = {};this.style = {};this._text = '';this.hidden = false;
 }
 removeAttribute(key) {delete this.attributes[key];}
 getRootNode() {return this.ownerDocument.rootNode;}
 append(...children) {this.children.push(...children);}
 setAttribute(key, value) {this.attributes[key] = String(value);}
 set textContent(value) {this._text = String(value);this.children = [];}
 get textContent() {return this._text + this.children.map(c=>c.textContent).join('');}
 set innerHTML(_) {throw Error('HTML rebuild');}
 get offsetWidth() {throw Error('layout read');}
 getBoundingClientRect() {throw Error('layout read');}
 attachShadow() {return this.shadowRoot = new Element('shadow-root', this.ownerDocument);}
}
export const walk = root => [root, ...root.children.flatMap(walk)];
const hasClass = (node, name) => (node.className || node.attributes.class || '').split(' ').includes(name);
export const byClass = (root, name) => walk(root).filter(n=>hasClass(n, name));
export const visibleText = root => root.hidden || root.style.display === 'none' ? '' : root._text + root.children.map(visibleText).join(' ');
export function paneDom({width=560,height=210,observer=true,cellId}={}) {
 let creates=0, observed, reads=0, size={width,height};
 const listeners=new Map();
 const document={
  createElement(tag) {creates++;const node=new Element(tag,document);Object.defineProperties(node,{
   clientWidth:{get(){reads++;return size.width;}},clientHeight:{get(){reads++;return size.height;}},
  });return node;},
  createElementNS(ns,tag) {creates++;return new Element(tag,document,ns);},
  defaultView:{addEventListener:(name,fn)=>listeners.set(name,fn),removeEventListener:name=>listeners.delete(name)},
 };
 if(observer) document.defaultView.ResizeObserver=class {
  constructor(callback){this.callback=callback;observed=this;this.disconnected=false;}
  observe(target){this.target=target;}
  disconnect(){this.disconnected=true;}
 };
 document.rootNode={host:{dataset:{cellId}}};
 const root=document.createElement('div'), controls=[];
 return {root,controls,creations:()=>creates,reads:()=>reads,get observer(){return observed;},
  setSize:(width,height)=>{size={width,height};},
  resize:(width,height)=>{size={width,height};if(observed)observed.callback([{target:observed.target,contentRect:size}]);else listeners.get('resize')?.();},
 };
}

export async function importPane(file) {
 const {registerHooks}=await import('node:module');
 const tool=new URL('../../src/dexstation/web_tools/finger-timeline/index.mjs',import.meta.url);
 const routes=registerHooks({resolve(specifier,context,next){
  return next(specifier==='/tools/finger-timeline/index.mjs' ? tool.href : specifier,context);
 }});
 try {return await import(new URL(`../../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/${file}`,import.meta.url));}
 finally {routes.deregister();}
}
